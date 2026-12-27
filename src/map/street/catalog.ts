// Both the overview and the street camera use the compiler's scaled Mercator grid.
export type RideLink = {
  to: string;
  name: string;
  km: number;
  start: [number, number, number];
  file: string;
};
export type City = {
  rides?: RideLink[];
  id: string;
  name: string;
  country: string;
  countries?: string[];
  lat: number;
  lon: number;
  radius: number;
  tile: number;
  km: number;
  graph: string;
  horizon: number;
  photo: string;
  surface?: string;
  skyline?: string;
  search?: string;
  shade: string;
  elevation: string;
  core?: [number, number, number, number];
  group?: string;
};
export type Position = { x: number; z: number };
export type Location = { lat: number; lon: number };
export const radians = Math.PI / 180;
export const degrees = 1 / radians;
const scale = (city: City) => 6378137 * Math.cos(city.lat * radians);
const northing = (lat: number) => Math.asinh(Math.tan(lat * radians));

export function project(city: City, { lat, lon }: Location): Position {
  return {
    x: scale(city) * radians * (lon - city.lon),
    z: scale(city) * (northing(city.lat) - northing(lat)),
  };
}

export function coordinates(city: City, { x, z }: Position): Location {
  return {
    lat: degrees * Math.atan(Math.sinh(northing(city.lat) - z / scale(city))),
    lon: city.lon + (x / scale(city)) * degrees,
  };
}

// The same half-open z14 rectangles own the car's vector tiles. Extra
// scenery outside each rectangle lets a camera cross while loading the next.
function grid({ lat, lon }: Location) {
  return { x: (lon + 180) * (16384 / 360), z: (1 - northing(lat) / Math.PI) * 8192 };
}

export function region(cities: City[], where: Location) {
  const { x, z } = grid(where);
  const owner = cities.find(({ core: b }) => b && x >= b[0] && z >= b[1] && x < b[2] && z < b[3]);
  if (owner) return owner;
  return cities.find((city) => {
    const { x, z } = project(city, where);
    return Math.max(Math.abs(x), Math.abs(z)) < city.radius;
  });
}

export function destinations(cities: City[]) {
  const seen = new Set<string>();
  return cities.filter((city) => {
    const key = city.group ?? city.id;
    if (seen.has(key)) return false;
    seen.add(key);
    return true;
  });
}

// Compare distances in metres, including across rows where the two local
// coordinate systems have slightly different scales. Keep a short overlap
// so a road following the boundary doesn't constantly switch regions.
export function neighbors(cities: City[], current: City) {
  const origin = grid(current);
  const metres = (2 * Math.PI * scale(current)) / 16384;
  const distances = cities.flatMap((city) => {
    if (!city.core || !current.core) return [];
    // Groups are destinations in the menu. Ownership is global, so a
    // neighbouring rectangle can be in another city or country.
    const [x0, y0, x1, y1] = current.core;
    const [l, t, r, b] = city.core;
    if (x1 < l || x0 > r || y1 < t || y0 > b) return [];
    const left = (l - origin.x) * metres,
      top = (t - origin.z) * metres;
    const right = (r - origin.x) * metres,
      bottom = (b - origin.z) * metres;
    const distance = ({ x, z }: Position) => Math.max(left - x, x - right, top - z, z - bottom);
    return distance({ x: 0, z: 0 }) < current.radius ? [{ city, distance }] : [];
  });
  return (p: Position) => {
    let nearest: City | undefined;
    let best = 145,
      outside = 0;
    for (const { city, distance } of distances) {
      const d = distance(p);
      if (city === current) outside = d;
      else if (d < best) {
        nearest = city;
        best = d;
      }
    }
    if (nearest) return { city: nearest, enter: outside > 8 && best <= 0 };
  };
}

const azimuth = (angle: number) => (((angle % 360) + 360) % 360).toFixed(1);

export function point({ lat, lon }: Location, bearing: number, travel?: number) {
  const values = [lat.toFixed(7), lon.toFixed(7), azimuth(bearing)];
  // Looking sideways or backwards must not move a shared camera to the
  // other carriageway. Older links use the viewing angle for both.
  if (travel !== undefined && azimuth(travel) !== values[2]) values.push(azimuth(travel));
  return values.join(",");
}

export function link(city: string, where?: Location, bearing = 0) {
  return "?map&street=" + encodeURIComponent(city) + (where ? "#" + point(where, bearing) : "");
}

export function pose(hash: string) {
  const values = hash.replace(/^#/, "").split(",");
  if (values.length < 2 || values.length > 4 || values.some((v) => !v || !Number.isFinite(+v))) return;
  const [lat, lon, bearing = 0, travel] = values.map(Number);
  if (Math.abs(lat) <= 85 && Math.abs(lon) <= 180) return { lat, lon, bearing, travel };
}

export async function catalog(): Promise<City[]> {
  const response = await fetch("./streets/index.json", { cache: "no-cache" });
  if (!response.ok) throw Error("Street coverage unavailable");
  const data = await response.json();
  if (data.version !== 1) throw Error("Please reload to see the latest street map");
  return Object.values(data.cities);
}

// Public OSM road viewpoints for the place picker. Extra regions fall back
// to the nearest road to their centre. No recording or panorama is required.
export const starts: Record<string, [number, number, number]> = {
  zurich: [47.3742818, 8.5365221, 214],
  lugano: [46.00221, 8.95028, 20],
  como: [45.8130368, 9.0793873, 260],
  bern: [46.9455053, 7.4584146, 53.4],
  berlin: [52.5089371, 13.3847542, 163.8],
  ljubljana: [46.0540867, 14.5056326, 105.5],
  stuttgart: [48.7810308, 9.188467, 24.6],
  paris: [48.8627792, 2.3417784, 198.6],
  vienna: [48.2136466, 16.379751, 15.1],
};
