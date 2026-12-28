// maps-plan: what the Maps workflow does for an event. A line of its own in a
// commit message starts a publication, so nobody has to click:
//
//   Maps: pack
//   Maps: publish ch-ticino-south ch-zurich
//   Maps: drop ch-lugano
//   Maps: rollback 2a80fc209963c844e354
import { execFileSync } from "node:child_process";
import { createHash } from "node:crypto";
import { appendFileSync, readFileSync } from "node:fs";
import { pathToFileURL } from "node:url";

const REGION = /^[a-z]{2}-[a-z0-9]+(?:-[a-z0-9]+)*$/, SNAPSHOT = /^[0-9a-f]{20}$/;

/** `partsOf` says into how many jobs a region is cut, and throws for one that doesn't exist. */
export function plan({ messages = [], regions = [], publish = false, rollback = "" }, partsOf) {
  const out = { regions: [...regions], drop: [], publish, rollback };
  for (const line of messages.join("\n").split(/\r?\n/)) {
    if (/^Maps: *pack *$/.test(line)) {
      out.publish = true;
      continue;
    }
    const [, verb, rest] = /^Maps: *(\w+) +(\S.*?) *$/.exec(line) ?? [];
    if (!verb) continue;
    const words = rest.split(/ +/);
    if (verb === "publish") out.regions.push(...words);
    else if (verb === "drop") out.drop.push(...words);
    else if (verb === "rollback" && words.length === 1) out.rollback = words[0];
    else throw Error(`Can't read "${line}"`);
    out.publish = true;
  }
  for (const name of [...out.regions, ...out.drop]) if (!REGION.test(name)) throw Error(`Bad region ${JSON.stringify(name)}`);
  if (out.rollback && !SNAPSHOT.test(out.rollback)) throw Error(`Bad snapshot ${JSON.stringify(out.rollback)}`);
  if (out.rollback && out.regions.length + out.drop.length) throw Error("Roll back on its own");
  const jobs = [...new Set(out.regions)].flatMap((name) => {
    const parts = partsOf(name);
    return parts === 1 ? [name] : Array.from({ length: parts }, (_, i) => `${name}@${i + 1}/${parts}`);
  });
  if (jobs.length > 256) throw Error("More than 256 jobs");
  return { jobs, drop: [...new Set(out.drop)], publish: Boolean(out.publish || out.rollback), rollback: out.rollback };
}

const read = (name) => {
  const [country, ...place] = name.split("-");
  return readFileSync(`regions/${country}/${place.join("-")}.toml`, "utf8");
};
const partsOf = (name) => Number(/^parts *= *(\d+)/m.exec(read(name))?.[1] ?? 1);
/** The big extracts the jobs share, for `curl` and `md5sum`. */
export function extracts(jobs, catalogue = (url) => JSON.parse(execFileSync("curl", ["-fsSL", "--retry", "3", url], { maxBuffer: 8 << 20 }))) {
  const files = new Set(), cantons = new Set();
  for (const name of new Set(jobs.map((job) => job.split("@")[0]))) {
    const text = read(name);
    files.add(`${/^md5 *= *"([0-9a-f]{32})"/m.exec(text)[1]} ${/^url *= *"(https:\/\/[\w./-]+\.osm\.pbf)"/m.exec(text)[1]}`);
    for (const [, canton] of text.matchAll(/"av-([a-z]{2})"/g)) cantons.add(canton.toUpperCase());
  }
  // All parts use the same edition of the cantonal land survey.
  for (const canton of cantons) {
    const item = catalogue(`https://geodienste.ch/stac/collections/av/items/av-${canton}`);
    const url = `https://geodienste.ch/downloads/shapefile/av/${canton}/deu/av_${canton}_shp_lv95.zip`;
    const asset = item.assets.shapefile_zip;
    if (asset?.href !== url || !/^[0-9a-f]{32}$/.test(asset.md5)) throw Error(`Invalid land survey for ${canton}`);
    files.add(`${asset.md5} ${url}`);
  }
  return [...files].sort();
}

if (import.meta.url === pathToFileURL(process.argv[1] ?? "").href) {
  const { GITHUB_EVENT_NAME: event, GITHUB_EVENT_PATH: path, GITHUB_OUTPUT: output, GITHUB_REF: ref } = process.env;
  const payload = JSON.parse(readFileSync(path, "utf8")), inputs = payload.inputs ?? {};
  const wish = event === "workflow_dispatch"
    ? { regions: inputs.rollback ? [] : JSON.parse(inputs.regions), publish: String(inputs.publish) === "true", rollback: inputs.rollback }
    : event === "schedule" ? { regions: ["ch-lugano"] }
    : event === "push" && ref === "refs/heads/main" ? { messages: payload.commits.map((c) => c.message) } : {};
  const result = plan(wish, partsOf);
  console.log(result);
  const files = extracts(result.jobs).join(";");
  const key = createHash("sha256").update(files).digest("hex");
  appendFileSync(output, `jobs=${JSON.stringify(result.jobs)}\ndrop=${result.drop.join(" ")}\npublish=${result.publish}\nrollback=${result.rollback}\nextracts=${files}\nextract_key=${key}\n`);
}
