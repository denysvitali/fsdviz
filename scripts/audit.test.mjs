import { mkdtempSync, mkdirSync, rmSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { expect, test } from "vitest";
import { prefixLength, recordings, review } from "./audit.mjs";

test("discover nested recordings in stable order, ignoring partial downloads", () => {
  const dir = mkdtempSync(join(tmpdir(), "audit-"));
  try {
    mkdirSync(join(dir, "a"));
    for (const name of ["b.fsdlog", "a/example.FSDV2", "c.fsdv2.part", "notes"]) writeFileSync(join(dir, name), "");
    expect(recordings(dir)).toEqual([join(dir, "a/example.FSDV2"), join(dir, "b.fsdlog")]);
  } finally {
    rmSync(dir, { recursive: true });
  }
});

test("review prioritizes repeated movement, escapes private details and keeps links optional", () => {
  const sample = (file, reversals) => ({ file, status: "sampled", windows: [{
    start: 1, frames: [{ lat: 47.376, lon: 8.54, t: 2 }],
    curbs: { comparisons: 1, reversals, jumps: 0, peak_m: 0.6, frames: 2, reversal_times_s: [], jump_times_s: [] },
    map: { status: "offline", gpsFrames: 1 },
  }] });
  const report = { summary: "test", seed: "<script>", drives: [sample("first", 0), sample("second<script>", 2)] };
  const page = review(report, false);
  expect(page.indexOf("<td>second")).toBeLessThan(page.indexOf("<td>first"));
  expect(page).not.toMatch(/<script>|google.com|47\.376/);
  const linked = review(report, true);
  expect(linked).toContain("Street View");
  expect(linked).not.toContain("<button");
});

test("only a complete prefix can be recovered from a truncated final block", async () => {
  const dir = mkdtempSync(join(tmpdir(), "audit-"));
  try {
    const path = join(dir, "recording");
    const block = Buffer.alloc(32);
    block.writeUInt32LE(20);
    const data = Buffer.concat([Buffer.alloc(8), block, block]);
    writeFileSync(path, data.subarray(0, -1));
    expect(await prefixLength(path)).toBe(40);
    for (const size of [39, 72]) {
      writeFileSync(path, data.subarray(0, size));
      await expect(prefixLength(path)).rejects.toThrow("No recoverable prefix");
    }
  } finally {
    rmSync(dir, { recursive: true });
  }
});
