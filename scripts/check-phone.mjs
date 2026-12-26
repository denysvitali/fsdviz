// Exercise the production site with the synthetic drive only.
import { mkdir, mkdtemp } from "node:fs/promises";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { preview } from "vite";
import { openReplay, options, prepareFrame } from "./replay-page.mjs";

const frames = await mkdtemp(join(tmpdir(), "fsdviz-phone-"));
console.log("Phone screenshots:", frames);
const server = await preview({ preview: { host: "127.0.0.1", port: 0 } });
try {
  // Keep shaders, models and map tiles warm across both zoom levels.
  const o = options(["--phone", "--scale=1", "--full", "--auto"]);
  const replay = await openReplay(server.resolvedUrls.local[0], "public/examples/zurich.fsdv2", o);
  try {
    for (const zoom of [0, 4]) {
      const dir = join(frames, `zoom-${zoom}`);
      await mkdir(dir);
      for (const stamp of ["23.0", "26.079"]) {
        await prepareFrame(replay, Number(stamp), { ...o, zoom });
        const path = join(dir, `Car-${stamp}.png`);
        await replay.page.screenshot({ path });
        replay.check();
        console.log(path);
      }
    }
  } finally {
    await replay.browser.close();
  }
} finally {
  await server.close();
}
