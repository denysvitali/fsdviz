// The commit and CI run this UI bundle was built from (scripts/build-info.mjs).
export interface UiBuild {
  sha: string;
  run: string;
  workflow: string;
  repo: string;
  dirty: boolean;
}
declare const __FSDVIZ_UI_BUILD__: UiBuild | undefined;

export const uiBuild: UiBuild =
  typeof __FSDVIZ_UI_BUILD__ === "undefined" ? { sha: "", run: "", workflow: "", repo: "", dirty: false } : __FSDVIZ_UI_BUILD__;

// "#57 · 1a2b3c4", "1a2b3c4-dirty" locally, "dev" without git.
export function buildLabel(b: UiBuild = uiBuild) {
  const sha = b.sha ? b.sha.slice(0, 7) + (b.dirty ? "-dirty" : "") : "dev";
  return b.run ? `#${b.run} · ${sha}` : sha;
}

export function buildTitle(b: UiBuild = uiBuild) {
  if (!b.sha) return "Development build without git metadata";
  const by = b.run ? ` by ${b.workflow || "CI"} run #${b.run}` : " locally";
  return `Built from ${b.sha}${b.dirty ? " with uncommitted changes" : ""}${by}`;
}

// Only clean builds link: a dirty tree isn't on GitHub.
export function buildUrl(b: UiBuild = uiBuild) {
  return b.repo && b.sha && !b.dirty ? `${b.repo}/commit/${b.sha}` : undefined;
}
