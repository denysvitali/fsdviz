// car: builds what the car embeds into dist-car/files, and
// packs it as dist-car/fsdviz-car.tar.gz (docs/car.md).
import { execFileSync } from "node:child_process";
import { copyFileSync, readFileSync, writeFileSync } from "node:fs";
import { resolve } from "node:path";
import { gzipSync } from "node:zlib";
import { build } from "vite";

const out = "dist-car/files", archive = "dist-car/fsdviz-car.tar.gz";
// Bump with any breaking change to docs/car.md § Contract: a car only installs
// releases of the contract its controller speaks.
const CONTRACT = 1;
// The dashboard and the controller open these files by name.
const names = { entryFileNames: "viewer.js", chunkFileNames: "[name].js", assetFileNames: "[name][extname]" };
// Bundle the regional vectors for the dashboard's offline view. Its worker
// and main thread must both load these bindings. Leave the site's pkg alone.
execFileSync(process.execPath, ["scripts/wasm.mjs", "--dashboard"], { stdio: "inherit" });
const bindings = resolve("viewer/target/dashboard");
await build({
  publicDir: false,
  resolve: { alias: [{ find: /^\.\.\/viewer\/pkg\//, replacement: bindings + "/" }] },
  build: {
    outDir: out, emptyOutDir: true, modulePreload: false,
    // Map textures travel with the existing landscape photos in viewer.js.
    assetsInlineLimit: (file) => file.endsWith(".webp") ? true : undefined,
    rollupOptions: { input: { viewer: "src/car.ts" }, preserveEntrySignatures: "strict", output: names },
  },
  worker: { format: "es", rollupOptions: { output: { entryFileNames: "worker.js" } } },
});
writeFileSync(`${out}/contract`, `${CONTRACT}\n`);
copyFileSync(`${bindings}/fsd_viewer.d.ts`, `${out}/fsd_viewer.d.ts`);
writeFileSync(`${out}/viewer.d.ts`, `import type { mount } from "./fsd_viewer";
export { LiveScene } from "./fsd_viewer";
/** Loads the viewer once. Resolves to its \`mount\`. */
export declare function start(): Promise<typeof mount>;
`);

// Ask Cargo for the output path: CARGO_TARGET_DIR can move it.
const artifact = execFileSync("cargo", [
  "build", "--locked", "--profile", "apviz", "--features", "native", "--message-format=json-render-diagnostics",
  "--bin", "fsd-apviz", "--manifest-path", "viewer/Cargo.toml",
], { stdio: ["ignore", "pipe", "inherit"], encoding: "utf8", maxBuffer: 16 << 20 }).trim().split("\n").map((l) => JSON.parse(l))
  .find((m) => m.reason === "compiler-artifact" && m.target.name === "fsd-apviz" && m.executable);
if (!artifact) throw Error("Cargo produced no AP renderer");
const elf = readFileSync(artifact.executable);
if (elf.readUInt32BE(0) !== 0x7f454c46 || elf[4] !== 2 || elf[5] !== 1 || elf.readUInt16LE(18) !== 62)
  throw Error("The AP renderer must target Linux x86-64");
writeFileSync(`${out}/fsd-apviz.gz`, gzipSync(elf, { level: 9 }));

// Fixed order, owner and times: the same files give the same archive.
execFileSync("tar", ["--sort=name", "--owner=0", "--group=0", "--numeric-owner", "--mtime=@0",
  "--use-compress-program=gzip -9n", "-cf", archive, "-C", out, "."]);
