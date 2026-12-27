// Both the overview and the street camera use the compiler's scaled Mercator grid.
export type City = {
  id: string;
  name: string;
  country: string;
  lat: number;
  lon: number;
  radius: number;
  tile: number;
  km: number;
  graph: string;
  horizon: number;
  photo: string;
  shade: string;
  elevation: string;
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

export function region(cities: City[], where: Location) {
  return cities.find((city) => {
    const { x, z } = project(city, where);
    return Math.max(Math.abs(x), Math.abs(z)) < city.radius;
  });
}

export function point({ lat, lon }: Location, bearing: number) {
  return [lat.toFixed(7), lon.toFixed(7), (((bearing % 360) + 360) % 360).toFixed(1)].join(",");
}

export function link(city: string, where?: Location, bearing = 0) {
  return "?map&street=" + encodeURIComponent(city) + (where ? "#" + point(where, bearing) : "");
}

export function pose(hash: string) {
  const values = hash.replace(/^#/, "").split(",");
  if (values.length < 2 || values.some((v) => !v || !Number.isFinite(+v))) return;
  const [lat, lon, bearing = 0] = values.map(Number);
  if (Math.abs(lat) <= 85 && Math.abs(lon) <= 180) return { lat, lon, bearing };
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
