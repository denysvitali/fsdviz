// buildInfo: what a UI bundle is built from, baked in as __FSDVIZ_UI_BUILD__
// (Vite `define`, see src/buildInfo.ts) by vite.config.ts.
// CI: GITHUB_SHA, GITHUB_RUN_NUMBER (the workflow's sequential run counter;
// job IDs are global and not comparable) and GITHUB_WORKFLOW. Elsewhere git
// answers, and uncommitted changes mark the build dirty.
// No git (a Docker build context): an empty sha, shown as "dev".
import { execFileSync } from "node:child_process";
import { fileURLToPath } from "node:url";

const ui = fileURLToPath(new URL("..", import.meta.url));
const git = (...args) => {
  try {
    return execFileSync("git", ["-C", ui, ...args], { encoding: "utf8", stdio: ["ignore", "pipe", "ignore"] }).trim();
  } catch {
    return "";
  }
};

// https://github.com/<owner>/<repo> from CI or an origin remote.
function repository(env) {
  if (env.GITHUB_REPOSITORY) return `${env.GITHUB_SERVER_URL || "https://github.com"}/${env.GITHUB_REPOSITORY}`;
  const m = git("remote", "get-url", "origin").match(/github\.com[:/]([^/\s]+\/[^/\s]+?)(?:\.git)?$/);
  return m ? `https://github.com/${m[1]}` : "";
}

export function buildInfo(env = process.env) {
  const ci = /^[0-9a-f]{40}$/.test(env.GITHUB_SHA ?? "");
  return {
    sha: ci ? env.GITHUB_SHA : git("rev-parse", "HEAD"),
    run: /^\d+$/.test(env.GITHUB_RUN_NUMBER ?? "") ? env.GITHUB_RUN_NUMBER : "",
    workflow: env.GITHUB_WORKFLOW ?? "",
    repo: repository(env),
    dirty: !ci && git("status", "--porcelain", "--", ".") !== "",
  };
}
