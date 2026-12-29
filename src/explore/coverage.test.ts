import { afterEach, expect, test, vi } from "vitest";
import { coverage, covers, toEye, units } from "./coverage";

afterEach(() => {
  vi.unstubAllGlobals();
});

test("reads the tiles with streets from a snapshot and skips the rest", () => {
  // format 2, a region with a name and the units 8599/5828 and 8600/5828.
  const packed = [0x97, 0x43, 0xc4, 0x2d, 0x98, 0x43, 0xc4, 0x2d];
  const region = [0x12, 2, 65, 66, 0x32, packed.length, ...packed];
  const found = units(new Uint8Array([8, 2, 0x12, region.length, ...region]));
  expect([...found]).toEqual(["8599/5828", "8600/5828"]);
  expect(covers(found, 46.003, 8.952)).toBe(true);
  expect(covers(found, 47.37, 8.54)).toBe(false);
  expect(units(new Uint8Array([8, 2]))).toEqual(new Set());
  expect(() => units(new Uint8Array([0x12, 9, 1]))).toThrow();
});

test("a saved aerial view opens in Explore with the camera behind the map centre", () => {
  const eye = toEye({ lat: 46, lon: 9, zoom: 16, bearing: 0, pitch: 45 }, 800);
  expect(eye.heading).toBe(0);
  expect(eye.pitch).toBe(-45);
  expect(eye.above).toBeCloseTo(704, 0);
  expect(eye.lat).toBeCloseTo(45.99368, 5);
  expect(eye.lon).toBe(9);
});

test("coverage fetches loose stores and seekable .fsdmap stores", async () => {
  const id = "0123456789abcdef0123";
  const channelBytes = new Uint8Array([0x0a, id.length, ...new TextEncoder().encode(id)]);
  const packed = [0x97, 0x43, 0xc4, 0x2d];
  const region = [0x12, 2, 65, 66, 0x32, packed.length, ...packed];
  const snapshotBytes = new Uint8Array([8, 2, 0x12, region.length, ...region]);

  const seen: string[] = [];
  vi.stubGlobal("fetch", async (input: string | URL) => {
    const url = String(input);
    seen.push(url);
    const body = url.endsWith(".fsdmap") || url.endsWith("channels/rolling.pb") ? channelBytes : snapshotBytes;
    return { ok: true, status: 200, arrayBuffer: async () => body.buffer };
  });

  const loose = await coverage("https://maps.example/dir/");
  expect([...loose]).toEqual(["8599/5828"]);
  expect(seen).toEqual([
    "https://maps.example/dir/channels/rolling.pb",
    `https://maps.example/dir/snapshots/${id}.pb`,
  ]);

  seen.length = 0;
  const fsdmap = await coverage("https://maps.example/releases/rolling.fsdmap");
  expect([...fsdmap]).toEqual(["8599/5828"]);
  expect(seen).toEqual([
    "https://maps.example/releases/rolling.fsdmap",
    `https://maps.example/releases/snapshot-${id}.pb`,
  ]);

  seen.length = 0;
  const trailing = await coverage("https://maps.example/releases/rolling.fsdmap/");
  expect([...trailing]).toEqual(["8599/5828"]);
  expect(seen).toEqual([
    "https://maps.example/releases/rolling.fsdmap",
    `https://maps.example/releases/snapshot-${id}.pb`,
  ]);
});
