// check-shaders: compiles every shader of the viewer and of the map in Chrome. Its compiler
// rejects code that Naga and WebGL accept, such as derivatives after a branch
// or || beside &&, and a page then stays blank. The replay in CI only draws
// some of them.
//
//   node scripts/check-shaders.mjs
import { execFileSync } from "node:child_process";
import { mkdtempSync, readdirSync, readFileSync, rmSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { manyTown } from "./many-town.mjs";
import { launch } from "./replay-page.mjs";

const dir = mkdtempSync(join(tmpdir(), "fsdviz-shaders-"));
let modules;
try {
  // These tests know all modules, and write them to the directory.
  for (const [manifest, ...test] of [
    ["viewer/Cargo.toml", "--features", "native,capture", "--lib", "--", "--exact", "render::shader::tests::every_module_validates"],
    [join(manyTown("viewer/Cargo.toml"), "crates/map-render/Cargo.toml"), "--target-dir", "viewer/target", "--all-features", "--lib", "--", "--exact", "pipelines::hands_its_shaders_to_chrome"],
  ]) {
    const before = readdirSync(dir).length;
    execFileSync("cargo", ["test", "--locked", "--manifest-path", manifest, ...test], { stdio: "inherit", env: { ...process.env, FSDVIZ_SHADERS: dir } });
    if (readdirSync(dir).length === before) throw Error(`No shaders from ${manifest}: was the test renamed?`);
  }
  modules = readdirSync(dir).map((file) => [file.replace(/\.wgsl$/, ""), readFileSync(join(dir, file), "utf8")]);
} finally {
  rmSync(dir, { recursive: true });
}
const browser = await launch(false);
try {
  const page = await browser.newPage();
  // WebGPU needs a secure context.
  await page.route("https://shaders.test/", (route) => route.fulfill({ contentType: "text/html", body: "" }));
  await page.goto("https://shaders.test/");
  const errors = await page.evaluate(async (modules) => {
    const adapter = await navigator.gpu?.requestAdapter();
    if (!adapter) throw Error("Chrome has no WebGPU here");
    const device = await adapter.requestDevice();
    // Whatever else fails, a broken module must be noticed.
    const probe = async (code) => (await device.createShaderModule({ code }).getCompilationInfo()).messages.filter((m) => m.type === "error");
    if (!(await probe("fn f(a: bool) -> bool { return a || a && a; }")).length) throw Error("Chrome accepted a broken shader");
    const found = [];
    for (const [label, code] of modules)
      for (const m of await probe(code)) found.push(`${label}: ${m.message}\n    ${code.split("\n")[m.lineNum - 1]?.trim()}`);
    return found;
  }, modules);
  // A shared file fails in every module.
  if (errors.length) throw Error(`Chrome rejects:\n${[...new Set(errors)].join("\n")}`);
  console.log(`Chrome compiles all ${modules.length} shader modules`);
} finally {
  await browser.close();
}
