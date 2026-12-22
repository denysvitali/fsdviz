import { expect, it } from "vitest";
import { buildLabel, buildTitle, buildUrl } from "./buildInfo";

const sha = "0123456789abcdef0123456789abcdef01234567";
const ci = { sha, run: "57", workflow: "FSD visualizer", repo: "https://github.com/o/r", dirty: false };

it("labels CI builds with the run number and short sha", () => {
  expect(buildLabel(ci)).toBe("#57 · 0123456");
  expect(buildTitle(ci)).toBe(`Built from ${sha} by FSD visualizer run #57`);
  expect(buildUrl(ci)).toBe(`https://github.com/o/r/commit/${sha}`);
});

it("marks local and git-less builds", () => {
  const local = { ...ci, run: "", workflow: "", dirty: true };
  expect(buildLabel(local)).toBe("0123456-dirty");
  expect(buildUrl(local)).toBeUndefined();
  expect(buildLabel({ ...local, sha: "" })).toBe("dev");
});
