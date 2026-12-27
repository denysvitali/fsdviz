// A worker receives the same compiled WebAssembly.Module as the dashboard.
// A named section belongs to the module, not to each worker's linear memory.
import { createHash } from "node:crypto";
import { appendFileSync, readFileSync } from "node:fs";
import { join } from "node:path";

function leb128(size) {
  const bytes = [];
  while (size > 127) {
    bytes.push((size & 127) | 128);
    size >>>= 7;
  }
  return Buffer.from([...bytes, size]);
}

export function embedStreets(wasm, root) {
  const { cities, version } = JSON.parse(readFileSync(join(root, "index.json"), "utf8"));
  if (version !== 1) throw Error("Unsupported street index");
  const written = new Set();
  for (const id of Object.keys(cities).sort()) {
    for (const [, , hash] of cities[id].live) {
      if (!/^[a-z0-9-]+$/.test(id) || !/^[0-9a-f]{20}$/.test(hash)) throw Error("Invalid street asset");
      const file = id + "/" + hash + ".zst";
      if (written.has(file)) continue;
      const bytes = readFileSync(join(root, file));
      if (bytes.length > 4 << 20 || createHash("sha256").update(bytes).digest("hex").slice(0, 20) !== hash)
        throw Error("Invalid regional tile " + file);
      const name = Buffer.from("./streets/" + file);
      const header = Buffer.concat([leb128(name.length), name]);
      appendFileSync(wasm, Buffer.concat([Buffer.of(0), leb128(header.length + bytes.length), header, bytes]));
      written.add(file);
    }
  }
  return written.size;
}
