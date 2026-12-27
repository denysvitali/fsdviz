// Coordinates of the local metre grid in scripts/surfaces/riva.py.
export const metres = (40075016.68557849 * Math.cos((46 * Math.PI) / 180)) / 2 ** 26;
export const origin = [8599 * 4096 + 1280, 5828 * 4096 + 3032];
export type Tree = [number, number, number];
export function toTile(x: number, z: number) {
  return [(origin[0] + x / metres) / 1024, (origin[1] + z / metres) / 1024];
}
