// @vitest-environment node
import { expect, it } from "vitest";
import { inflatePage } from "./inflate";

it("restores a cache page only at its declared size", async () => {
  const data = new Uint8Array(96 << 10).fill(29);
  const compressed = new Blob([data]).stream().pipeThrough(new CompressionStream("deflate"));
  const deflate = await new Response(compressed).blob();
  const size = data.length;
  expect((await inflatePage({ deflate, size })).every(b => b === 29)).toBe(true);
  for (const n of [size - 1, size + 1, 0, (64 << 20) + 1]) {
    await expect(inflatePage({ deflate, size: n })).rejects.toThrow();
  }
  await expect(inflatePage({ deflate: deflate.slice(0, -6), size })).rejects.toThrow();
});
