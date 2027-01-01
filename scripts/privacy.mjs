// Offline only. Never add inputs, candidates or review material to the checkout.
import { randomInt } from "node:crypto";
import { mkdirSync, readFileSync, realpathSync, statSync, writeFileSync } from "node:fs";
import { dirname, join, relative, resolve, sep } from "node:path";
import { fileURLToPath } from "node:url";
import { parseArgs } from "node:util";
import { requireValid } from "./privacy/read.mjs";
import { second, survey, windowFor } from "./privacy/route.mjs";
import { excerpt } from "./privacy/export.mjs";
import { analyze, marker, review } from "./privacy/analyze.mjs";

const { positionals: [action, dir, ...inputs], values } = parseArgs({
  allowPositionals: true, options: { radius: { type: "string" }, trim: { type: "string" } },
});
const prepare = action === "prepare";
requireValid((prepare || action === "analyze") && inputs.length && dir && (prepare || !Object.keys(values).length),
  "Usage: pnpm privacy prepare NEW_DIR RAW... [--radius metres] [--trim seconds] or pnpm privacy analyze DIR RAW...");
const root = realpathSync(fileURLToPath(new URL("../", import.meta.url)));
function outside(path) {
  const rel = relative(root, realpathSync(path));
  requireValid(rel === ".." || rel.startsWith(".." + sep), "Use private paths outside the checkout");
}
inputs.forEach(outside);
outside(dirname(resolve(dir)));
if (prepare) mkdirSync(dir, { mode: 0o700 });
outside(dir);
requireValid((statSync(dir).mode & 0o077) === 0, "Use a private directory (0700)");
const write = (name, data) => writeFileSync(join(dir, name), data, { mode: 0o600, flag: "wx" });
const read = name => readFileSync(join(dir, name));
const policy = prepare ? {
  format: marker,
  radius: Number(values.radius ?? 1200), trim: Number(values.trim ?? 90), offsets: [],
} : JSON.parse(read("cuts.json"));
const { radius, trim, offsets } = policy;
requireValid(Number.isSafeInteger(radius) && radius >= 500 && Number.isSafeInteger(trim) && trim >= 30,
  "Minimum radius 500 m and trim 30 s");
const files = inputs.map(path => readFileSync(path));
const surveys = files.map(survey);
const points = surveys.flatMap(s => s.protectedPoints);
const reports = files.map((file, i) => {
  const s = surveys[i], w = windowFor(s, points, radius, trim);
  // Vary both cut distances independently to avoid giving away the
  // intersection of known-radius circles on paired return journeys.
  if (prepare) {
    const max = Math.min(25, Math.floor((Number(w.duration / second) - 32) / 2));
    requireValid(max >= 5, "Need at least 42 seconds for variable cuts");
    offsets.push([randomInt(5, max + 1), randomInt(5, max + 1)]);
  }
  const pair = offsets[i];
  requireValid(pair?.length === 2 && pair.every(x => Number.isSafeInteger(x) && x >= 5));
  const from = s.fixes.find(p => p.ns >= w.from + BigInt(pair[0]) * second)?.ns;
  const to = s.fixes.findLast(p => p.ns <= w.to - BigInt(pair[1]) * second)?.ns;
  requireValid(from && to && to - from >= 30n * second, "Excerpt too short");
  const expected = excerpt(file, { from, to }), name = `drive-${i+1}.fsdv2`;
  if (prepare) write(name, expected);
  const report = analyze(read(name), expected, points, radius);
  report.original = s.counts;
  report.removed = [(from - s.start) / second, (s.end - to) / second];
  console.log(`Drive ${i+1} · ${report.duration.toFixed(1)} s · ${report.route.length} fixes · minimum clearance ${Math.floor(report.nearest)} m · ${report.stops.length} stops`);
  return report;
});
requireValid(offsets.length === inputs.length);
if (prepare) write("cuts.json", JSON.stringify(policy));
const html = review(reports);
if (prepare) write("review.html", html);
else requireValid(read("review.html").equals(Buffer.from(html)), "Report differs from analysis");
console.log("Open review.html privately. Location and behavior remain identifiable.");
