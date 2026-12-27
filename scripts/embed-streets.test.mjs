import { createHash } from "node:crypto";
import { mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { expect, it } from "vitest";
import { embedStreets } from "./embed-streets.mjs";

it("reads offline vector sections independently without per-worker Wasm memory", () => {
  const root = mkdtempSync(join(tmpdir(), "street-module-"));
  try {
    const wasm = join(root, "empty.wasm");
    // Minimal module exporting one 64 KiB memory as 'm'.
    writeFileSync(wasm, Buffer.from("0061736d010000000503010001070501016d0200", "hex"));
    mkdirSync(join(root, "test"));
    const data = Buffer.alloc(128 * 1024, 7);
    const hash = createHash("sha256").update(data).digest("hex").slice(0, 20);
    const name = "test/" + hash + ".zst";
    const index = { version: 1, cities: { test: { live: [[0, 0, hash], [0, 1, hash]] } } };
    writeFileSync(join(root, "index.json"), JSON.stringify(index));
    writeFileSync(join(root, name), data);
    expect(embedStreets(wasm, root)).toBe(1);
    const module = new WebAssembly.Module(readFileSync(wasm));
    const sections = WebAssembly.Module.customSections(module, "./streets/" + name);
    expect(sections).toHaveLength(1);
    expect(Buffer.from(sections[0]).equals(data)).toBe(true);
    for (let i = 0; i < 3; i++) {
      const instance = new WebAssembly.Instance(module);
      expect(instance.exports.m.buffer.byteLength).toBe(65536);
    }
    writeFileSync(join(root, name), "bad");
    expect(() => embedStreets(wasm, root)).toThrow(/Invalid regional tile/);
  } finally {
    rmSync(root, { recursive: true });
  }
});
