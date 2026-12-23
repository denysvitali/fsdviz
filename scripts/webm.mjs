// Stream one JPEG per frame. Backpressure keeps a long capture bounded,
// and a failed encoder must never look like a successful export.
import { spawn } from "node:child_process";
import pwCore from "playwright-core/lib/coreBundle";

export function webm(file, fps, overwrite = false) {
  const ffmpeg = spawn(pwCore.registry.registry.findExecutable("ffmpeg").executablePath(), [
    "-loglevel", "error", "-f", "image2pipe", "-c:v", "mjpeg", "-r", String(fps), "-i", "pipe:0",
    overwrite ? "-y" : "-n", "-an", "-c:v", "libvpx-vp9", "-crf", "24", "-b:v", "0", "-deadline", "realtime",
    "-cpu-used", "6", "-row-mt", "1", "-threads", "4", file,
  ], { stdio: ["pipe", "ignore", "inherit"] });
  ffmpeg.stdin.on("error", () => {}); // also reported by the write callback
  const closed = new Promise((done) => {
    ffmpeg.on("error", done);
    ffmpeg.on("close", done);
  });
  return {
    async write(jpeg) {
      const failed = await new Promise((done) => ffmpeg.stdin.write(jpeg, done));
      if (failed) throw Error(`ffmpeg stopped: ${failed.message}`);
    },
    async finish() {
      ffmpeg.stdin.end();
      const code = await closed;
      if (code !== 0) throw Error(`ffmpeg stopped with ${code}`);
    },
    async abort() {
      ffmpeg.kill();
      await closed;
    },
  };
}
