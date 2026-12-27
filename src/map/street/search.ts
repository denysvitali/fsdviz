import { coordinates, degrees, project, type City, type Position } from "./catalog";
import { at, type Network } from "./network";
import { read } from "./stream";

type Street = { name: string; city: City; point: Position; bearing: number };
type Option = Street & { key: string; distance: number; direction: string };

function spelling(value: string) {
  return value
    .toLowerCase()
    .normalize("NFKD")
    .replace(/ß/g, "ss")
    .replace(/œ/g, "oe")
    .replace(/æ/g, "ae")
    .replace(/ø/g, "o")
    .replace(/ł/g, "l")
    .replace(/đ/g, "d")
    .replace(/[^\p{L}\p{N}]/gu, "");
}

// Resolve identifiers only within the current published group. Coordinates
// are local centimetres and headings tenths of a degree, as in the compiler.
export async function streetIndex(cities: City[], city: City) {
  if (!city.group) return [];
  const group = new Map(cities.filter((item) => item.group === city.group).map((item) => [item.id, item]));
  const source = [...group.values()].find((item) => item.search);
  if (!source?.search) return [];
  if (!/^[a-f0-9]{20}$/.test(source.search)) throw Error("Invalid street index");
  const rows = JSON.parse(
    new TextDecoder().decode(await read(source, source.search, AbortSignal.timeout(8000))),
  );
  if (!Array.isArray(rows)) throw Error("Invalid street index");
  return rows.map((row): Street => {
    if (!Array.isArray(row) || row.length !== 5) throw Error("Invalid street entry");
    const [name, id, x, z, yaw] = row;
    const target = group.get(id);
    if (
      !target ||
      typeof name !== "string" ||
      !name.trim() ||
      ![x, z, yaw].every(Number.isInteger) ||
      Math.max(Math.abs(x), Math.abs(z)) > target.radius * 100 ||
      yaw < 0 ||
      yaw >= 3600
    )
      throw Error("Invalid street destination");
    return { name, city: target, point: { x: x / 100, z: z / 100 }, bearing: yaw / 10 };
  });
}

export class StreetNames {
  private readonly choices: Option[] = [];
  constructor(
    readonly city: City,
    private readonly origin: Position,
    network: Network,
  ) {
    // Preserve the longest local stretch, even with older catalogs or offline.
    for (const [name, edges] of network.byStreet) {
      const edge = edges.reduce((a, b) => (a.length > b.length ? a : b));
      const way = { edge, flip: false };
      const point = at(way, edge.length / 2);
      const next = at(way, edge.length / 2 + 3);
      this.add({ name, city, point, bearing: Math.atan2(next.x - point.x, point.z - next.z) * degrees });
    }
  }

  extend(streets: Street[]) {
    for (const entry of streets) if (entry.city !== this.city) this.add(entry);
  }

  private add(street: Street) {
    const p =
      street.city === this.city ? street.point : project(this.city, coordinates(street.city, street.point));
    const x = p.x - this.origin.x,
      z = p.z - this.origin.z;
    const distance = Math.hypot(x, z);
    const compass = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"];
    const direction = compass[(Math.round((Math.atan2(x, -z) * 4) / Math.PI) + 8) % 8];
    this.choices.push({ ...street, key: spelling(street.name), distance, direction });
  }

  matches(value: string) {
    const query = spelling(value);
    if (!query) return [];
    const rank = (item: Option) => (item.key === query ? 0 : item.key.startsWith(query) ? 1 : 2);
    return this.choices
      .filter((item) => item.key.includes(query))
      .sort(
        (a, b) =>
          rank(a) - rank(b) ||
          Number(b.city === this.city) - Number(a.city === this.city) ||
          a.distance - b.distance,
      )
      .slice(0, 5);
  }
}

export function streetPicker(
  regions: City[],
  input: HTMLInputElement,
  list: HTMLElement,
  status: HTMLElement,
  jump: (target: City, point: Position, bearing: number) => Promise<boolean>,
) {
  let names: StreetNames | undefined, loading: Promise<void> | undefined;
  let cached: { group?: string; data: Promise<Street[]> } | undefined;
  let options: Option[] = [],
    selected = -1;
  function message(text = "") {
    status.textContent = text;
    status.hidden = !text;
  }
  async function choose(item: Option) {
    if (await jump(item.city, item.point, item.bearing)) {
      input.value = "";
      input.blur();
    } else if (names) message("Could not open this street. Try again.");
  }
  function render(items: Option[]) {
    selected = -1;
    options = items;
    input.removeAttribute("aria-activedescendant");
    input.setAttribute("aria-expanded", String(!!items.length));
    list.hidden = !items.length;
    list.replaceChildren(
      ...items.map((item, i) => {
        const button = document.createElement("button");
        button.id = "street-match-" + i;
        button.type = "button";
        button.tabIndex = -1;
        button.setAttribute("role", "option");
        button.setAttribute("aria-selected", "false");
        button.textContent = item.name;
        const distance = document.createElement("span");
        const d = item.distance;
        distance.textContent =
          d < 5
            ? "Here"
            : (d < 1000 ? Math.round(d) + " m" : (d / 1000).toFixed(1) + " km") + " " + item.direction;
        button.append(distance);
        button.onclick = () => choose(item);
        return button;
      }),
    );
  }

  input.oninput = () => {
    input.setCustomValidity("");
    render(names?.matches(input.value) ?? []);
  };
  input.onkeydown = (event) => {
    if (!options.length || event.isComposing) return;
    if (event.key === "Escape") {
      event.preventDefault();
      event.stopPropagation();
      render([]);
    } else if (event.key === "ArrowDown" || event.key === "ArrowUp") {
      event.preventDefault();
      const n = options.length;
      const down = event.key === "ArrowDown";
      selected = selected < 0 ? (down ? 0 : n - 1) : (selected + (down ? 1 : -1) + n) % n;
      const active = list.children[selected];
      for (const option of list.children) option.setAttribute("aria-selected", String(option === active));
      input.setAttribute("aria-activedescendant", active.id);
      active.scrollIntoView({ block: "nearest" });
    }
  };
  input.form!.onsubmit = async (event) => {
    event.preventDefault();
    if (!names) return;
    const current = names,
      value = input.value;
    if (selected >= 0) return choose(options[selected]);
    // An exact local match must never wait for connectivity.
    if (options[0]?.key !== spelling(value)) await loading;
    if (current !== names || input.value !== value) return;
    const first = names.matches(value)[0];
    if (first) return choose(first);
    input.setCustomValidity("Choose a street in " + names.city.name + ".");
    input.reportValidity();
  };

  return {
    open(city: City, network: Network, origin: Position) {
      const current = (names = new StreetNames(city, origin, network));
      input.placeholder = "Street in " + city.name;
      input.setCustomValidity("");
      render(current.matches(input.value));
      if (!cached || cached.group !== city.group)
        cached = { group: city.group, data: streetIndex(regions, city) };
      const request = cached;
      loading = request.data
        .then((data) => {
          if (names !== current) return;
          current.extend(data);
          if (selected < 0) render(current.matches(input.value));
        })
        .catch(() => {
          if (cached === request) cached = undefined;
          if (names === current) message("Only nearby streets are available. Reopen Places to retry.");
        });
    },
    close() {
      names = undefined;
      message();
      render([]);
    },
  };
}
