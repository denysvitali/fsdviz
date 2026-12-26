// Exercise the production site with the synthetic drive only.
import { spawn } from "node:child_process";
import { once } from "node:events";
import { mkdtemp } from "node:fs/promises";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { preview } from "vite";

const frames = await mkdtemp(join(tmpdir(), "fsdviz-phone-"));
console.log("Phone screenshots:", frames);
const server = await preview({ preview: { host: "127.0.0.1", port: 0 } });
try {
  for (const zoom of [0, 4]) {
    const capture = spawn(process.execPath, [
      "scripts/replay-frames.mjs", server.resolvedUrls.local[0], "public/examples/zurich.fsdv2",
      join(frames, `zoom-${zoom}`), "--phone", "--scale=1", "--full", "--auto", `--zoom=${zoom}`, "23", "26.079",
    ], { stdio: "inherit" });
    const [code, signal] = await once(capture, "exit");
    if (code !== 0) throw Error(`Phone capture failed at zoom ${zoom} (${signal ?? code})`);
  }
} finally {
  await server.close();
}
