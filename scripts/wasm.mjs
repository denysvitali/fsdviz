// Keep local capture bindings separate from the site and dashboard.
import { execFileSync } from "node:child_process";
import { copyFileSync, mkdirSync, mkdtempSync, readdirSync, renameSync, rmSync, statSync } from "node:fs";
import { dirname, join } from "node:path";
import { embedStreets } from "./embed-streets.mjs";
import { manyTown } from "./many-town.mjs";

// The pictures of many-town's renderer. The page, the car's bundle and our
// older layers use them, so every build has them.
mkdirSync("explorer/pictures", { recursive: true });
const checkout = manyTown("viewer/Cargo.toml");
for (const name of ["leaves", "bark", "ground", "facades", "lawn", "hills", "relief", "shops"])
  copyFileSync(join(checkout, `assets/landscape/${name}.webp`), `explorer/pictures/${name}.webp`);

if (process.argv.includes("--explorer")) {
  explorer();
  process.exit();
}
const capture = process.argv.includes("--capture");
const dashboard = process.argv.includes("--dashboard");
const out = capture ? "viewer/target/capture" : dashboard ? "viewer/target/dashboard" : "viewer/pkg";
const wasm = compile("fsd_viewer", [
  "--manifest-path", "viewer/Cargo.toml",
  ...(capture ? ["--features", "capture", "--", "-Ccodegen-units=8"] : []),
  ...(dashboard ? ["--features", "dashboard"] : []),
]);
// Captures can run side by side, so leave up-to-date bindings alone.
const made = (file) => statSync(file, { throwIfNoEntry: false })?.mtimeMs ?? 0;
if (capture && made(`${out}/fsd_viewer_bg.wasm`) > Math.max(
  made(wasm), made("public/streets/index.json"), made("scripts/wasm.mjs"), made("scripts/embed-streets.mjs"),
)) process.exit();
// Never append to a module another capture can read. Publish its completed
// Wasm last, so a failed pack cannot pass the freshness test above.
if (capture) mkdirSync(out, { recursive: true });
const stage = capture ? mkdtempSync(out + "-") : out;
const modulePath = "fsd_viewer_bg.wasm";
const binary = join(stage, modulePath);
try {
  // Without --omit-default-module-path Vite would emit the module twice.
  run("wasm-bindgen", "--target", "web", "--omit-default-module-path", "--out-dir", stage, wasm);
  if (!capture) run("wasm-opt", "-O3", "--all-features", binary, "-o", binary);
  if (dashboard || capture) {
    const count = embedStreets(binary, "public/streets");
    console.log(`Packed ${count} offline street tiles outside Wasm linear memory`);
  }
  if (capture) {
    for (const file of readdirSync(stage, { recursive: true })) {
      if (file === modulePath || !statSync(join(stage, file)).isFile()) continue;
      mkdirSync(dirname(join(out, file)), { recursive: true });
      renameSync(join(stage, file), join(out, file));
    }
    renameSync(binary, join(out, modulePath));
  }
} finally {
  if (capture) rmSync(stage, { recursive: true, force: true });
}

function run(cmd, ...args) {
  execFileSync(cmd, args, { stdio: "inherit" });
}

/** Builds a library to WebAssembly and returns its path. */
function compile(name, args) {
  // No rlib: its metadata alone takes ~300 MB (viewer/Cargo.toml).
  const messages = execFileSync("cargo", [
    "rustc", "--lib", "--crate-type", "cdylib", "--locked", "--release", "--target", "wasm32-unknown-unknown",
    "--message-format=json-render-diagnostics", ...args,
  ], { stdio: ["ignore", "pipe", "inherit"], encoding: "utf8", maxBuffer: 16 << 20 });
  const wasm = messages.trim().split("\n").map((line) => JSON.parse(line))
    .find((m) => m.reason === "compiler-artifact" && m.target.name === name)?.filenames.find((f) => f.endsWith(".wasm"));
  if (!wasm) throw Error(`Cargo produced no ${name} WebAssembly`);
  return wasm;
}

/** The map explorer, and with more code its inspector, both from many-town. */
function explorer() {
  for (const [out, features] of [["pkg", []], ["pkg/inspector", ["--features", "inspector"]]]) {
    const dir = join("explorer", out);
    const wasm = compile("fsdviz_explorer", ["--manifest-path", "explorer/Cargo.toml", ...features]);
    run("wasm-bindgen", "--target", "web", "--omit-default-module-path", "--out-name", "map_explorer", "--out-dir", dir, wasm);
    const binary = join(dir, "map_explorer_bg.wasm");
    run("wasm-opt", "-O3", "--all-features", binary, "-o", binary);
  }
}
