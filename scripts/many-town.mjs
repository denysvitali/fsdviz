// many-town: where Cargo keeps the checkout of many-town that a manifest pins.
import { execFileSync } from "node:child_process";
import { resolve } from "node:path";

export function manyTown(manifest) {
  const metadata = execFileSync("cargo", ["metadata", "--locked", "--format-version", "1", "--manifest-path", manifest],
    { stdio: ["ignore", "pipe", "inherit"], encoding: "utf8", maxBuffer: 64 << 20 });
  const crate = JSON.parse(metadata).packages.find((p) => p.name === "map-render");
  if (!crate) throw Error(`${manifest} has no map-render`);
  // <many-town>/crates/map-render/Cargo.toml
  return resolve(crate.manifest_path, "../../..");
}
