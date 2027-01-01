// check-private: fails when something private or proprietary is about to be
// committed or published. CI runs it on the sources and on the built site.
//
//   node scripts/check-private.mjs [dir …]   (default: every tracked or new file)
import { execFileSync } from "node:child_process";
import { readdirSync, readFileSync, statSync } from "node:fs";
import { basename, join } from "node:path";

/** Synthetic recordings only: see scripts/zurich.mjs. */
const RECORDINGS = new Set(["zurich.fsdv2", "speed.fsdv2"]);
const RULES = [
  ["Google API key", /AIza[0-9A-Za-z_-]{35}/],
  ["token or private key", /gh[pousr]_[0-9A-Za-z]{36}|github_pat_\w{40}|-----BEGIN [A-Z ]*PRIVATE KEY/],
  ["shared drive link", /(drive|docs)\.google\.com\/|drive\.usercontent\.google/],
  ["private cluster link", /\.svc\.cluster\.local\b/i],
  // Recorder file names carry the time of a real drive. Made-up ones in tests
  // end in .000000000Z.
  ["recording name", /20\d{6}T\d{6}(?!\.000000000Z)/],
];

const walk = (dir) => readdirSync(dir, { withFileTypes: true }).flatMap((e) => (e.isDirectory() ? walk(join(dir, e.name)) : join(dir, e.name)));
const dirs = process.argv.slice(2);
const files = dirs.length
  ? dirs.flatMap(walk)
  : execFileSync("git", ["ls-files", "-z", "--cached", "--others", "--exclude-standard"], { encoding: "utf8" }).split("\0").filter(Boolean);
if (!files.length) throw Error("Nothing to check");

const problems = [];
for (const file of files) {
  if (!statSync(file, { throwIfNoEntry: false })?.isFile()) continue;
  const bytes = readFileSync(file), text = bytes.toString("latin1");
  if (/("format"\s*:\s*|<meta name=)"fsdviz-private-audit"/.test(text)) problems.push(`${file}: private audit`);
  // Only the cluster index in the contributor instructions is public.
  const checked = file === "AGENTS.md" ? text.replace(/`http:\/\/fsdlogs\.fsdlogs\.svc\.cluster\.local:8080\/`/, "") : text;
  for (const [what, pattern] of RULES) if (pattern.test(checked)) problems.push(`${file}: ${what}`);
  if (/\.fsd(v2|log)$/i.test(file) || text.startsWith("FSDLOG\0"))
    if (!RECORDINGS.has(basename(file))) problems.push(`${file}: recording`);
  if (/\.mp4$/i.test(file) && bytes.includes(Buffer.from("prft")) && bytes.includes(Buffer.from("moof")))
    problems.push(`${file}: timestamped camera footage`);
  // Record clip (ui/view/clip.rs), including numbered browser downloads.
  if (/^replay-\d+(?:\.\d+)?s(?: \(\d+\))?\.(?:webm|mp4)$/i.test(basename(file)))
    problems.push(`${file}: replay clip`);
  if (/^(clip(?:\.partial)?\.webm|frame-[\d.e+-]+\.png|(?:street|roadcam)-[\d.e+-]+\.jpg|sheet\.jpg)$/i.test(basename(file)) ||
      (/\.html?$/i.test(file) && text.includes('name="fsdviz-private-capture"')))
    problems.push(`${file}: local car capture`);
  if (/\.(glb|gltf|pck|scn|tscn|scenes)$/i.test(file) || text.startsWith("glTF"))
    if (!text.includes('"generator":"fsdviz scripts/models.mjs"')) problems.push(`${file}: model not made by scripts/models.mjs`);
}
if (problems.length) {
  console.error(problems.join("\n"));
  process.exit(1);
}
console.log(`${files.length} files: no keys, private recordings, drive links or foreign models`);
