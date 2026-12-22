// @vitest-environment node
import { expect, it } from "vitest";
import { decoder, expandPool, type WorkerLike } from "./pool";

class FakeWorker implements WorkerLike {
  static instances: FakeWorker[] = [];
  static handler: (w: FakeWorker, data: unknown) => void = () => {};
  onmessage: ((ev: MessageEvent) => void) | null = null;
  onerror: ((ev: ErrorEvent) => void) | null = null;
  onmessageerror: ((ev: MessageEvent) => void) | null = null;
  terminated = false;
  constructor() {
    FakeWorker.instances.push(this);
  }
  postMessage(data: unknown) {
    FakeWorker.handler(this, data);
  }
  terminate() {
    this.terminated = true;
  }
}

const mod = {} as WebAssembly.Module;

it("rejects null replies, recovers on retry, and disables after three failures", async () => {
  FakeWorker.instances = [];
  let mode: "null" | "ok" | "hang" = "null";
  FakeWorker.handler = (w, data) => {
    if (data === mod) return;
    if (mode === "null") queueMicrotask(() => w.onmessage?.({ data: null } as MessageEvent));
    else if (mode === "ok") queueMicrotask(() => w.onmessage?.({ data } as MessageEvent));
  };
  const run = decoder(FakeWorker, 40, 50);
  await expect(run(mod, new Uint8Array([1]))).rejects.toThrow("Decoder worker unavailable");
  expect(FakeWorker.instances[0].terminated).toBe(true);

  mode = "ok";
  const ok = await run(mod, new Uint8Array([2, 3]));
  expect([...ok!]).toEqual([2, 3]);

  mode = "hang";
  for (let i = 0; i < 3; i++) {
    await expect(run(mod, new Uint8Array([i]))).rejects.toThrow("Decoder worker unavailable");
  }
  expect(run(mod, new Uint8Array([9]))).toBeUndefined();
});

it("runs expandPool jobs concurrently across slots up to limit", async () => {
  FakeWorker.instances = [];
  const pending: Array<() => void> = [];
  FakeWorker.handler = (w, data) => {
    if (data instanceof Uint8Array) {
      pending.push(() => w.onmessage?.({ data: new Uint8Array([data[0] + 10]) } as MessageEvent));
    }
  };
  const { expand, limit } = expandPool(FakeWorker, 3, 200);
  expect(limit).toBe(3);
  const a = expand(mod, new Uint8Array([1]));
  const b = expand(mod, new Uint8Array([2]));
  const c = expand(mod, new Uint8Array([3]));
  expect(expand(mod, new Uint8Array([4]))).toBeUndefined();
  expect(FakeWorker.instances.length).toBe(3);
  for (const finish of pending) finish();
  const out = await Promise.all([a!, b!, c!]);
  expect(out.map((u) => u[0])).toEqual([11, 12, 13]);
});
