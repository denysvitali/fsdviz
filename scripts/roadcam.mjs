// RoadSnapshots stores one keyframe per MP4 fragment. Its prft box
// gives the UTC of that picture, including long stops between pictures.
import { execFileSync } from "node:child_process";
import { closeSync, fstatSync, mkdtempSync, openSync, readSync, readdirSync, renameSync, rmSync } from "node:fs";
import { join, resolve } from "node:path";

export function snapshotTimes(file, startNs) {
  const fd = openSync(file, "r");
  try {
    const { size } = fstatSync(fd);
    const header = Buffer.alloc(32);
    const times = [];
    let fragment = false;
    for (let pos = 0; pos < size;) {
      const n = readSync(fd, header, 0, header.length, pos);
      const length = header.readUInt32BE();
      if (n < 8 || length < 8 || pos + length > size) throw Error("Invalid RoadSnapshots box");
      const type = header.toString("ascii", 4, 8);
      if (type === "prft") {
        if (fragment || length !== 32 || header[8] !== 1) throw Error("Invalid snapshot clock");
        // Keep the fractional NTP seconds until after subtracting the log origin.
        const utc = (header.readBigUInt64BE(16) * 1_000_000_000n >> 32n) - 2_208_988_800_000_000_000n;
        const time = Number(utc - startNs) / 1e9;
        if (times.length && time <= times.at(-1)) throw Error("Snapshot times must increase");
        times.push(time);
        fragment = true;
      } else if (type === "moof") {
        if (!fragment) throw Error("Missing snapshot clock");
        fragment = false;
      }
      pos += length;
    }
    if (!times.length || fragment) throw Error("Expected a RoadSnapshots MP4 with one UTC clock per fragment");
    return times;
  } finally {
    closeSync(fd);
  }
}

export function roadcam(file, out, startNs, duration) {
  const times = snapshotTimes(file, startNs);
  const pairs = new Map();
  times.forEach((time, i) => {
    if (time >= 0 && time <= duration) pairs.set(time, { file: `roadcam-${i + 1}.jpg`, number: i + 1 });
  });
  if (!pairs.size) throw Error("No snapshots overlap this recording");
  // Decode in order. Constant-rate output would repeat pictures across
  // gaps and shift every subsequent comparison. Strip all metadata.
  const stage = mkdtempSync(join(out, ".roadcam-"));
  try {
    execFileSync("ffmpeg", [
      "-nostdin", "-loglevel", "error", "-xerror", "-protocol_whitelist", "file", "-f", "mov", "-i", resolve(file),
      "-map", "0:v:0", "-map_metadata", "-1", "-fps_mode", "passthrough", "-enc_time_base", "1:90000", "-frames:v", String(times.length + 1),
      "-q:v", "2", "-f", "image2", "roadcam-%d.jpg",
    ], { cwd: stage, stdio: "inherit" });
    if (readdirSync(stage).length !== times.length) throw Error("Snapshot clocks and decoded pictures differ in count");
    for (const { file } of pairs.values()) renameSync(join(stage, file), join(out, file));
  } finally {
    rmSync(stage, { recursive: true, force: true });
  }
  console.log(`${pairs.size} of ${times.length} front-camera pictures overlap`);
  return pairs;
}
