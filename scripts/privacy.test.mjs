import { expect, test } from "vitest";
import { f32, f64, u8, u32, vector } from "./uisv.mjs";
import { magic, records } from "./privacy/read.mjs";
import { block, epoch, excerpt, frame } from "./privacy/export.mjs";
import { analyze, review } from "./privacy/analyze.mjs";
import { second, survey, windowFor } from "./privacy/route.mjs";

const rad = Math.PI / 180;
const start = epoch + 123456n * second;
const point = i => ({ ns: start + BigInt(i) * second, lat: 47.37 * rad, lon: (8.53 + i * .0001) * rad });
const fixes = Array.from({ length: 121 }, (_, i) => point(i));

test("protect both journeys, split at returns and gaps, and fail closed on short windows", () => {
  const trip = { start, end: fixes.at(-1).ns, fixes };
  const w = windowFor(trip, [point(70)], 50, 10);
  expect(w.from).toBe(point(10).ns);
  expect(w.to).toBeLessThan(point(70).ns);
  expect(() => windowFor(trip, [point(70)], 500, 10)).toThrow(/continuous/);
  const gaps = fixes.filter((_, i) => i % 25);
  expect(() => windowFor({ ...trip, fixes: gaps }, [], 50, 10)).toThrow(/continuous/);
});

test("reconstruct numeric replay and reject extra channels, nested data and altered bytes", () => {
  const secret = Buffer.from("synthetic-notice");
  const text = vector(secret.length, secret);
  const raw = Buffer.concat([magic, block(Buffer.concat(fixes.flatMap(({ ns, lat, lon }, i) => [
    frame(ns, i, 9, { 5: f32(600), 14: text, 26: f64(lat, lon), 52: text }),
    frame(ns, i, 1, { 1: f32(30), 11: Buffer.concat([u32(123), f32(100 + i, 33, 0)]) }),
    frame(ns, i, 42, { 9: f64(47.37, 8.53) }),
    frame(ns, i, 200, { 0: text }),
    frame(ns, i, 2, { 0: [{ 0: u8(1), 15: text }] }),
  ])))]);
  const s = survey(raw);
  expect(s.protectedPoints).toHaveLength(3);
  const candidate = excerpt(raw, windowFor(s, s.protectedPoints, 100, 30));
  expect([0x20, 0x60, 0xa0]).toContain(candidate[24]); // single-segment Zstd, as required by log/block.rs
  const report = analyze(candidate, candidate, s.protectedPoints, 100);
  expect(report.counts).toEqual({ 1: 61, 2: 61, 9: 61 });
  expect(review([{ ...report, original: s.counts, removed: [30, 30] }])).toContain("fsdviz-private-audit");
  for (const { payload } of records(candidate)) expect(payload.includes(secret)).toBe(false);
  const first = records(candidate);
  expect(first.next().value.ns).toBe(epoch);
  const { table } = first.next().value;
  expect(table.b.readFloatLE(table.field(11) + 4)).toBe(0);
  expect(() => analyze(candidate, candidate, [point(40)], 100)).toThrow(/Protected/);
  for (const [id, data] of [[42, { 9: f64(47.37, 8.53) }], [2, { 0: [{ 15: text }], 1: [], 4: f32(0), 5: u32(0) }]]) {
    const altered = Buffer.concat([candidate, block(frame(epoch + 61n * second, 183, id, data))]);
    expect(() => analyze(altered, altered, s.protectedPoints, 100)).toThrow(/Forbidden|Unexpected/);
  }
  expect(() => analyze(candidate, raw, s.protectedPoints, 100)).toThrow(/differs/);
  expect(() => survey(candidate.subarray(0, -1))).toThrow(/block/);
});
