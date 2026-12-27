import { expect, it } from "vitest";
// @ts-expect-error plain JavaScript, bundled into the viewer's wasm glue
import { slim } from "../viewer/src/scenery/overture.js";

const text = (s: string) => [...new TextEncoder().encode(s)];
const field = (n: number, bytes: number[]) => [(n << 3) | 2, bytes.length, ...bytes];
const value = (s: string) => field(4, field(1, text(s)));

it("keeps a road's id to the last bit, and drops provenance", async () => {
  // Nine bytes: more than a JavaScript number holds.
  const id = [0xb9, 0x94, 0xa3, 0xf1, 0xd2, 0x84, 0x9c, 0x81, 0x42];
  const feature = [8, ...id, ...field(2, [0, 0, 1, 1, 2, 2]), 24, 2, ...field(4, [9, 0, 0, 10, 2, 2])];
  const keys = ["class", "subtype", "sources"].flatMap((k) => field(3, text(k)));
  const values = ["primary", "road", "someone"].flatMap(value);
  const tile = field(3, [...field(1, text("segment")), ...field(2, feature), ...keys, ...values]);
  const out: Uint8Array = await slim(new Uint8Array(tile));
  const has = (part: number[]) => out.some((_, i) => part.every((b, k) => out[i + k] === b));
  expect(has([8, ...id])).toBe(true);
  expect(has(text("primary"))).toBe(true);
  expect(has(text("someone"))).toBe(false);
});

it("keeps linear and polygon water features while dropping point water", async () => {
  const mk = (type: number) => [
    ...field(2, [0, 0, 1, 1]),
    24,
    type,
    ...field(4, [9, 0, 0, 10, 2, 2]),
  ];
  const keys = ["class", "subtype", "sources"].flatMap((k) => field(3, text(k)));
  const values = ["river", "river", "prov"].flatMap(value);
  const tile = field(3, [
    ...field(1, text("water")),
    ...field(2, mk(1)),
    ...field(2, mk(2)),
    ...field(2, mk(3)),
    ...keys,
    ...values,
  ]);
  const out: Uint8Array = await slim(new Uint8Array(tile));
  const has = (part: number[]) => out.some((_, i) => part.every((b, k) => out[i + k] === b));
  expect(has([24, 1])).toBe(false);
  expect(has([24, 2])).toBe(true);
  expect(has([24, 3])).toBe(true);
  expect(has(text("prov"))).toBe(false);
});
