// Local Linux CLI. No drive names or coordinates in progress messages.
import { execFile, execFileSync } from "node:child_process";
import { createHash, randomBytes } from "node:crypto";
import { createReadStream, createWriteStream, mkdtempSync, rmSync, readFileSync, readdirSync, statSync, writeFileSync } from "node:fs";
import { open } from "node:fs/promises";
import { pipeline } from "node:stream/promises";
import { join, relative, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { parseArgs, promisify } from "node:util";
import { directory, mapLinks } from "./capture-plan.mjs";
import { compareMap } from "./audit-map.mjs";

const run = promisify(execFile);
const help = `pnpm run audit <folder-or-file> [options]
  --samples 4    Random non-overlapping five-second windows per recording (1–100)
  --seed text    Repeat a run (default: random, saved in the private report)
  --pbf file     Regional OSM PBF (repeatable, needs Osmium and Shapely)
  --osm file     Local Overpass JSON with geometry
  --online       Send approximate sample areas to OSM Overpass (default: offline)
  --out dir      Empty private directory outside the repository (default: temporary)
  --links        Include Street View and satellite links in the private report
See docs/audit.md for coverage and interpretation.`;

export function recordings(path) {
  if (statSync(path).isFile()) return [path];
  return readdirSync(path, { recursive: true, withFileTypes: true })
    .filter(e => e.isFile() && /\.fsd(v2|log)$/i.test(e.name))
    .map(e => join(e.parentPath, e.name)).sort();
}

async function digest(path) {
  const hash = createHash("sha256");
  for await (const chunk of createReadStream(path)) hash.update(chunk);
  return hash.digest("hex");
}

// A transfer can stop in the final block. Retry only this specific failure,
// with a private copy that ends on a complete FSDLOG v2 block boundary.
// The native reader still validates block sizes, compression and checksums.
export async function prefixLength(file) {
  const input = await open(file);
  try {
    const { size } = await input.stat();
    const header = Buffer.alloc(12);
    let offset = 8;
    while (offset + header.length <= size) {
      const { bytesRead } = await input.read(header, 0, header.length, offset);
      if (bytesRead !== header.length) throw Error("Recording changed during audit");
      const end = offset + header.length + header.readUInt32LE();
      if (end > size) break;
      offset = end;
    }
    if (offset === 8 || offset === size) throw Error("No recoverable prefix");
    return offset;
  } finally {
    await input.close();
  }
}

async function measure(worker, file, id, count, seed, out) {
  const read = async (source, key) => {
    const { stdout } = await run(worker, [source, String(count), seed + "/" + key], { maxBuffer: 32 << 20, encoding: "utf8" });
    return JSON.parse(stdout);
  };
  try {
    return await read(file, id);
  } catch (error) {
    if (error.stderr?.trim() !== 'Error: "Incomplete block"') throw error;
    const bytes = await prefixLength(file);
    const scratch = mkdtempSync(join(out, ".prefix-"));
    try {
      const copy = join(scratch, "recording");
      await pipeline(createReadStream(file, { end: bytes - 1 }), createWriteStream(copy, { flags: "wx", mode: 0o600 }));
      return { ...await read(copy, await digest(copy)), prefixBytes: bytes };
    } finally {
      rmSync(scratch, { recursive: true, force: true });
    }
  }
}

const escape = text => String(text).replaceAll("&", "&amp;").replaceAll("<", "&lt;").replaceAll(">", "&gt;");
const marker = "fsdviz-private-audit";
const flags = ({ curbs, map }) => [
  curbs.reversals && "curb reversal", curbs.jumps && "curb jump",
  map.buildingHits && "footprint", map.crossingUnmarked && "unmarked crossing",
  map.nearbyMarked && "possible missing crossing", map.crossingUnmatched && "unmatched crossing",
].filter(Boolean);

// All lanes share the same five-second time axis. Preserve gaps.
function timeline({ frames, curbs, start }) {
  const timed = times => frames.map((f, i) => times.some(t => t <= f.t + 1e-8 && (!i || t > frames[i - 1].t + 1e-8)));
  const lanes = [
    ["GPS", frames.map(f => Number.isFinite(f.lat)), "#19847a"],
    ["Paint", frames.map(f => f.crossingCoverage), "#397ab4"],
    ["Jump", timed(curbs.jump_times_s), "#cd6200"],
    ["Return", timed(curbs.reversal_times_s), "#b12757"],
  ];
  return `<svg viewBox="0 0 258 64" width="258" role="img" aria-label="Five seconds of coverage and curb events">${lanes.map(([label, values, color], i) =>
    `<g transform="translate(0 ${i * 16})"><text y="11" font-size="11">${label}</text><rect x="54" width="200" height="12" fill="#edf1f4"/>${
      values.map((on, j) => on ? `<rect x="${54 + j * 4}" width="4" height="12" fill="${color}"><title>${label} at ${(start + j/10).toFixed(2)} s</title></rect>` : "").join("")
    }</g>`).join("")}</svg>`;
}

// A section stays fixed in world coordinates. Show the movement from its
// first observation and the car-relative location at the flagged frame.
function curbTrace({ samples, time_s, right_m, ahead_m, reversal, step_m }) {
  const [[first, origin]] = samples;
  const values = samples.map(([, x]) => x - origin);
  const span = Math.max(0.5, ...values.map(Math.abs));
  const points = samples.map(([t], i) => {
    const u = 6 + (t - first) / (time_s - first) * 246;
    return [u.toFixed(1), (48 - values[i] * 40 / span).toFixed(1)];
  });
  const location = (n, positive, negative) => Math.abs(n).toFixed(1) + " m " + (n >= 0 ? positive : negative);
  const events = [step_m >= 0.5 && "Jump", reversal && "Reversal"].filter(Boolean).join(" + ") || "Peak step";
  return `<figure style="margin:1em 0"><figcaption><b>${events} at ${time_s.toFixed(2)} s</b><br>
    ${location(right_m, "right", "left")} · ${location(ahead_m, "ahead", "behind")}</figcaption>
    <svg width="258" viewBox="0 0 258 96" role="img" aria-label="Lateral movement from first observation">
      <path d="M6 48H252" stroke="#acbfc9" stroke-dasharray="4 2"/>
      <polyline points="${points.join(" ")}" fill="none" stroke="${reversal ? "#b12757" : "#cd6200"}" stroke-width="2"/>
      <circle cx="252" cy="${points.at(-1)[1]}" r="3" fill="#183344"/>
    </svg><br>${(time_s - first).toFixed(2)} s · ±${span.toFixed(2)} m scale · ${step_m.toFixed(2)} m last step</figure>`;
}

export function review(report, links) {
  const rows = report.drives.flatMap(d => (d.windows ?? []).map(w => ({ ...w, file: d.file + (d.status === "partial" ? " (partial)" : "") })));
  rows.sort((a, b) => b.curbs.reversals - a.curbs.reversals || flags(b).length - flags(a).length || b.curbs.jumps - a.curbs.jumps);
  const metrics = [
    ["Curb comparisons", w => w.curbs.comparisons], ["Jumps", w => w.curbs.jumps],
    ["Reversals", w => w.curbs.reversals], ["Footprint overlaps", w => w.map.buildingHits],
    ["Unmatched rows", w => w.map.crossingUnmatched], ["Possible missing paint", w => w.map.nearbyMarked],
    ["Unmarked conflicts", w => w.map.crossingUnmarked], ["OSM coverage", w => w.map.status === "ok"],
  ].map(([label, test]) => `<div><strong>${rows.filter(test).length}</strong> ${label}</div>`).join("");
  const table = rows.map(w => {
    const { curbs: c, map: m, frames } = w;
    const event = c.reversal_times_s[0] ?? c.jump_times_s[0] ?? m.evidence?.find(e => ["footprint", "unmarked", "nearby-marked", "unmatched"].includes(e.kind))?.t ?? w.start + 2.5;
    const fix = frames.filter(f => Number.isFinite(f.lat)).sort((a,b) => Math.abs(a.t-event) - Math.abs(b.t-event))[0];
    const link = links && fix ? mapLinks([fix.lat, fix.lon, fix.heading], { compare: false }) : "";
    const { traces = [], ...curbs } = c;
    const evidence = { curbs, map: m };
    return `<tr><td>${escape(w.file)}<br>${w.start.toFixed(3)}–${(w.start+5).toFixed(3)} s<br>${link}
      <td>${c.comparisons ? `${c.reversals} reversals · ${c.jumps} jumps<br>${c.peak_m.toFixed(2)} m peak` : "No curb comparison"}
      <td>${timeline(w)}<br>${c.frames} curb · ${frames.filter(f => f.crossingCoverage).length} paint · ${m.gpsFrames} GPS<br>OSM ${m.status}
      <td><details><summary>${flags(w).join(", ") || "Details"}</summary>${traces.map(curbTrace).join("")}<pre>${escape(JSON.stringify(evidence, null, 2))}</pre></details>`;
  }).join("");
  return `<!doctype html><meta charset="utf-8"><meta name="${marker}"><meta name="referrer" content="no-referrer">
<title>Drive audit</title><style>section{display:flex;flex-wrap:wrap;gap:1em;background:#eef7f6;padding:1em}strong{display:block;font-size:1.4em;color:#17665f}body{font:15px/1.5 system-ui;margin:3%;color:#183344}th{background:#edf1f4}td:first-child{overflow-wrap:anywhere;max-width:28em}tr:hover{background:#fafafa}table{border-collapse:collapse;width:100%}td,th{padding:.7em;border-bottom:1px solid #ccc;text-align:left;vertical-align:top}summary{cursor:pointer;color:#07668d}pre{max-width:36em;overflow:auto}</style>
<h1>Private drive audit</h1><p>${escape(report.summary)} · Seed ${escape(report.seed)}</p>
<h2>Windows by finding and coverage</h2><section>${metrics}</section>
<p>Review leads only. Footprints precede wall placement. Paint comes from inferred crossings. Missing coverage is inconclusive.
${links ? "Opening external links shares a location." : ""}</p>
<table><thead><tr><th>Recording and time<th>Curb motion<th>Frames out of 50<th>Evidence<tbody>${table}</table>
<p>Map comparisons © <a href="https://www.openstreetmap.org/copyright">OpenStreetMap contributors</a> (ODbL)</p>
${report.drives.filter(d => d.status !== "sampled").map(d => `<p>${escape(d.file)} — ${escape(d.status)}</p>`).join("")}`;
}

export function summarize(report) {
  const { drives } = report;
  const windows = drives.flatMap(d => d.windows ?? []);
  const number = status => drives.filter(d => d.status === status).length;
  const errors = windows.filter(w => w.map.status === "error").length;
  const partial = number("partial") ? `${number("partial")} partial, ` : "";
  report.summary = `${number("sampled")} sampled, ${partial}${number("short")} short, ${number("duplicate")} duplicates, ${number("failed")} failed. ${windows.length} windows, ${windows.filter(w => flags(w).length).length} flagged, ${errors} map errors`;
  return !windows.length || number("failed") > 0 || errors > 0;
}

export async function compareRegions(drives, files, out) {
  const windows = drives.flatMap(d => d.windows ?? []);
  const boxes = windows.flatMap(w => {
    const points = w.frames.flatMap(f => [f, ...f.crossings]).filter(p => Number.isFinite(p.lat) && Number.isFinite(p.lon));
    if (!points.length) return [];
    const xs = points.map(p => p.lon), ys = points.map(p => p.lat);
    const pad = 0.003 / Math.max(0.1, Math.cos(ys[0] * Math.PI / 180));
    return [[Math.min(...xs) - pad, Math.min(...ys) - 0.003, Math.max(...xs) + pad, Math.max(...ys) + 0.003]];
  });
  const osm = JSON.parse(execFileSync("python3", ["scripts/audit-osm.py", out, ...files.map(f => resolve(f))],
    { input: JSON.stringify(boxes), maxBuffer: 256 << 20, encoding: "utf8" }));
  for (const w of windows) w.map = await compareMap(w.frames, { osm });
}

async function main() {
  const { values, positionals } = parseArgs({ allowPositionals: true, options: {
    samples: { type: "string", default: "4" }, seed: { type: "string" }, out: { type: "string" },
    pbf: { type: "string", multiple: true }, osm: { type: "string" }, online: { type: "boolean" }, links: { type: "boolean" }, help: { type: "boolean" },
  } });
  if (values.help) return console.log(help);
  const count = Number(values.samples);
  if (positionals.length !== 1 || count < 1 || count > 100 || !Number.isInteger(count) || [values.online, values.osm, values.pbf].filter(v => v !== undefined).length > 1)
    throw Error(help);
  const path = resolve(positionals[0]), files = recordings(path);
  const base = statSync(path).isFile() ? resolve(path, "..") : path;
  if (!files.length) throw Error("No FSDLOG recordings found");
  const options = { online: values.online, osm: values.osm && JSON.parse(readFileSync(values.osm, "utf8")) };
  if (values.osm !== undefined && !Array.isArray(options.osm?.elements)) throw Error("Expected Overpass JSON");
  const out = directory(values.out);
  const seed = values.seed ?? randomBytes(8).toString("hex");
  const drives = [], seen = new Map(), comparisons = [];
  const report = { format: marker, seed, samples: count, drives };
  const build = execFileSync("cargo", ["build", "--locked", "--manifest-path", "viewer/Cargo.toml",
    "--features", "native,capture", "--example", "audit", "--release", "--message-format=json-render-diagnostics"],
    { encoding: "utf8", stdio: ["ignore", "pipe", "inherit"], maxBuffer: 16 << 20 });
  const worker = build.trim().split("\n").map(s => JSON.parse(s)).find(m => m.target?.name === "audit" && m.executable)?.executable;
  if (!worker) throw Error("Missing audit worker");
  console.log(`Private output in ${out}`);
  for (const file of files) {
    const drive = { file: relative(base, file) };
    drives.push(drive);
    try {
      const id = await digest(file);
      if (seen.has(id)) {
        drive.status = "duplicate";
        drive.duplicateOf = seen.get(id);
      } else {
        Object.assign(drive, await measure(worker, file, id, count, seed, out));
        // Overpass serializes and rate-limits requests while the next log decodes.
        for (const w of drive.windows) comparisons.push(compareMap(w.frames, options).then(map => { w.map = map; }));
        drive.status = !drive.windows.length ? "short" : drive.prefixBytes ? "partial" : "sampled";
        seen.set(id, drive.file);
      }
    } catch (error) {
      drive.status = "failed";
      drive.error = error.stderr?.trim() || error.code || "Unable to analyze recording";
    }
    console.log(`${drives.length}/${files.length} ${drive.status}`);
  }
  await Promise.all(comparisons);
  if (values.pbf) {
    try {
      await compareRegions(drives, values.pbf, out);
    } catch {
      console.error("Regional extract failed. Check the PBF files and Osmium dependencies.");
      for (const drive of drives) for (const w of drive.windows ?? [])
        w.map = { gpsFrames: w.map.gpsFrames, status: "error", error: "Regional extract failed" };
    }
  }
  const failed = summarize(report);
  const write = (name, data) => writeFileSync(join(out, name), data, { flag: "wx", mode: 0o600 });
  write("audit.json", JSON.stringify(report));
  write("index.html", review(report, values.links));
  console.log(report.summary);
  if (failed) process.exitCode = 1;
}

if (process.argv[1] === fileURLToPath(import.meta.url)) await main();
