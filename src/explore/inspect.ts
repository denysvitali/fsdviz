// The Map Inspector's panel. Only loaded for `?inspect`.
import type { Explorer } from "../../crates/map-explorer/pkg/inspector/map_explorer";

const LAYERS = { borders: "Tile borders and ids", roads: "Road centre lines", evidence: "Evidence of paint, buildings, crossings", notes: "Compiler notes", wireframe: "Wireframe" };
const COLOURS = ["Map", "Level of detail", "Materials", "Normals"];
const EVIDENCE = { surveyed: "#2ecc71", measured: "#1abcc4", mapped: "#468cff", detected: "#ffb020", inferred: "#e854d6", procedural: "#f0483c", unknown: "#969696" };

const make = <K extends keyof HTMLElementTagNameMap>(tag: K, text = "", props: Record<string, string> = {}) => {
  const out = document.createElement(tag);
  Object.assign(out, props);
  if (text) out.textContent = text;
  return out;
};
const link = (text: string, href: string) => make("a", text, { href, target: "_blank", rel: "noopener noreferrer" });
const mega = (v: number) => (v / 1e6).toFixed(1);

export function panel(root: HTMLElement, current: () => unknown, wake: () => void) {
  const explorer = () => current() as Explorer | undefined;
  root.querySelector("#inspector")?.remove();
  const box = make("aside", "", { id: "inspector", className: "bar" });
  const [stats, picked, legend] = [make("pre"), make("section"), make("p", "", { className: "legend" })];
  for (const [name, text] of Object.entries(LAYERS)) {
    const input = make("input", "", { type: "checkbox" });
    input.onchange = () => (explorer()?.layer(name, input.checked), wake());
    const label = make("label");
    label.append(input, text);
    box.append(label);
  }
  const colours = make("select");
  colours.append(...COLOURS.map((c, i) => new Option(c, String(i))));
  colours.onchange = () => (explorer()?.paint(Number(colours.value)), wake());
  const label = make("label", "Colours ");
  label.append(colours);
  for (const [name, colour] of Object.entries(EVIDENCE)) {
    const item = make("span", name);
    item.style.setProperty("--colour", colour);
    legend.append(item, " ");
  }
  // Nothing goes to Google before the click.
  const pano = make("button", "Google Street View here ↗");
  pano.onclick = () => {
    const [lat, lon, , heading] = explorer()!.whereabouts();
    window.open(`https://www.google.com/maps/@?api=1&map_action=pano&viewpoint=${lat.toFixed(7)},${lon.toFixed(7)}&heading=${heading.toFixed(1)}`, "_blank", "noopener,noreferrer");
  };
  picked.append(make("small", "Click the map to see what it is."));
  box.append(label, legend, pano, picked, stats);
  root.append(box);
  const labels = root.querySelector("#labels")!;

  return {
    show() {
      const s = explorer()?.stats();
      if (!s) return;
      stats.textContent = [
        `${s.backend} · CPU ${s.cpu.toFixed(1)} ms, at most ${s.peak.toFixed(1)} · frame ${s.pace.toFixed(0)} ms`,
        `${s.draws} draws · ${(s.triangles / 1000).toFixed(0)}k triangles · ${s.instances} copies`,
        `${s.tiles} tiles drawn, ${s.known} known, ${s.waiting} to come`,
        `GPU ${mega(s.gpuBytes)} + ${mega(s.fixedBytes)} MB · CPU ${mega(s.cpuBytes)} MB`,
        `${mega(s.downloaded)} MB read · ${s.requests} running · ${s.failed} failed · ${s.corrupt} corrupt`,
        `format ${s.format ?? "–"} · ${s.shards ?? 0} shards`,
        ...s.sources.map((v: { id: string; version: string; license: string }) => `${v.id} ${v.version} (${v.license})`),
      ].join("\n");
    },
    label() {
      const all: { x: number; y: number; text: string }[] = explorer()?.labels() ?? [];
      labels.replaceChildren(...all.map(({ x, y, text }) => {
        const out = make("span", text);
        out.style.left = `${(x + 1) * 50}%`;
        out.style.top = `${(1 - y) * 50}%`;
        return out;
      }));
    },
    pick(x: number, y: number) {
      const found = explorer()?.pick(x, y);
      if (!found) return void picked.replaceChildren(make("small", "Nothing known there."));
      const list = make("dl");
      const facts: [string, string][] = [["evidence", found.evidence + (found.confidence ? `, ${found.confidence} %` : "")], ["source", found.source], ["dataset", found.dataset], ["at", found.at], ...found.facts];
      for (const [key, value] of facts) if (value) list.append(make("dt", key), make("dd", value));
      picked.replaceChildren(make("h2", `${found.kind}${found.id === "0" ? "" : ` ${found.id}`}`), list);
      if (found.osm) picked.append(link("OpenStreetMap ↗", found.osm));
    },
  };
}
