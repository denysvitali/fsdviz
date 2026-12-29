// maps-plan: what the Maps workflow does for an event. A line of its own in a
// commit message starts a publication, so nobody has to click:
//
//   Maps: pack
//   Maps: publish ch-ticino-south ch-zurich
//   Maps: drop ch-lugano
//   Maps: rollback 2a80fc209963c844e354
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
  const regions_sorted = [...new Set(out.regions)].sort();
  const drop = [...new Set(out.drop)].sort();
  const key = out.rollback ? `rollback-${out.rollback}`
    : regions_sorted.length || drop.length ? [...regions_sorted, ...drop.map((d) => `drop-${d}`)].join("+")
    : out.publish ? "pack" : "";
  return { jobs, drop, publish: Boolean(out.publish || out.rollback), rollback: out.rollback, key };
}

const read = (name) => {
  const [country, ...place] = name.split("-");
  return readFileSync(`regions/${country}/${place.join("-")}.toml`, "utf8");
};

function osmExtracts(text, name) {
  const found = [];
  for (const section of text.split(/^(?=\[)/m)) {
    if (!/^(?:\[osm\]|\[\[osm\]\])\s*(?:#.*)?$/.test(section.split(/\r?\n/, 1)[0])) continue;
    const md5 = /^md5 *= *"([0-9a-f]{32})"/m.exec(section)?.[1];
    const url = /^url *= *"(https:\/\/[\w./-]+\.osm\.pbf)"/m.exec(section)?.[1];
    if (!md5 || !url) throw Error(`Invalid OSM extract for ${name}`);
    found.push(`${md5} ${url}`);
  }
  if (!found.length) {
    const inline = /^osm *= *(\[[\s\S]*?\]|\{[^}]*\})/m.exec(text)?.[1];
    for (const [, block] of inline?.matchAll(/\{([^}]+)\}/g) ?? []) {
      const md5 = /\bmd5 *= *"([0-9a-f]{32})"/.exec(block)?.[1];
      const url = /\burl *= *"(https:\/\/[\w./-]+\.osm\.pbf)"/.exec(block)?.[1];
      if (!md5 || !url) throw Error(`Invalid OSM extract for ${name}`);
      found.push(`${md5} ${url}`);
    }
  }
  if (!found.length) throw Error(`Invalid OSM extract for ${name}`);
  return found;
}

/** Resolve each region once, sharing its extracts across all parts. */
export function buildPlan(wish, readRegion = read) {
  const extracts = new Set();
  const result = plan(wish, (name) => {
    const text = readRegion(name);
    for (const extract of osmExtracts(text, name)) extracts.add(extract);
    const parts = Number(/^parts *= *(\d+)/m.exec(text)?.[1] ?? 1);
    if (!parts) throw Error(`No build parts for ${name}`);
    return parts;
  });
  // Keep individual plaza builds in the same seam check as the corridor.
  const plazas = result.jobs.filter((job) => /^it-a[0-9]+-/.test(job) || job === "at-bosruck" || job === "si-hrusica");
  const highways = result.jobs.filter((job) => /^[a-z]{2}-transit(?:-|@|$)/.test(job) || plazas.includes(job));
  return { ...result, highways, plazas, extracts: [...extracts].sort() };
}

if (import.meta.url === pathToFileURL(process.argv[1] ?? "").href) {
  const { GITHUB_EVENT_NAME: event, GITHUB_EVENT_PATH: path, GITHUB_OUTPUT: output, GITHUB_REF: ref } = process.env;
  const payload = JSON.parse(readFileSync(path, "utf8")), inputs = payload.inputs ?? {};
  const wish = event === "workflow_dispatch"
    ? { regions: inputs.rollback ? [] : JSON.parse(inputs.regions), publish: String(inputs.publish) === "true", rollback: inputs.rollback }
    : event === "schedule" ? { regions: ["ch-lugano"] }
    : event === "push" && ref === "refs/heads/main" ? { messages: payload.commits.map((c) => c.message) } : {};
  const result = buildPlan(wish);
  console.log(result);
  appendFileSync(output, `jobs=${JSON.stringify(result.jobs)}\nhighways=${JSON.stringify(result.highways)}\nplazas=${JSON.stringify(result.plazas)}\ndrop=${result.drop.join(" ")}\npublish=${result.publish}\nrollback=${result.rollback}\nextracts=${result.extracts.join(";")}\nkey=${result.key}\n`);
}
