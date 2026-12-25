import type { CompressedPage } from "./inflate";

export type WorkerLike = Pick<Worker, "postMessage" | "terminate" | "onmessage" | "onerror" | "onmessageerror">;

export interface ParkingScan {
  parking: Uint8Array<ArrayBuffer>;
  bytes: Uint8Array<ArrayBuffer>;
  width: number;
  height: number;
}

export interface Roadside {
  verge: Uint8Array<ArrayBuffer>;
}

export interface Terrain {
  terrain: Uint8Array<ArrayBuffer>;
}

export function decoder(Decoder: new () => WorkerLike, timeoutMs = 15000, idleMs = 3000) {
  let worker: WorkerLike | undefined;
  let failures = 0;
  let idle: ReturnType<typeof setTimeout> | undefined;
  let busy = false;
  return (module: WebAssembly.Module | null, bytes: Uint8Array | CompressedPage | ParkingScan | Roadside | Terrain, width?: number, height?: number) => {
    // A replacement recording may start while the last block is in flight.
    if (failures >= 3 || busy) return;
    clearTimeout(idle);
    busy = true;
    return new Promise<Uint8Array>((resolve, reject) => {
      let settled = false;
      const fail = () => {
        if (settled) return;
        settled = true;
        busy = false;
        failures++;
        worker?.terminate();
        worker = undefined;
        reject(new Error("Decoder worker unavailable"));
      };
      const timer = setTimeout(fail, timeoutMs);
      try {
        if (!worker) {
          worker = new Decoder();
          if (module) worker.postMessage(module);
        }
        worker.onerror = worker.onmessageerror = () => {
          clearTimeout(timer);
          fail();
        };
        worker.onmessage = (event) => {
          if (settled) return;
          clearTimeout(timer);
          if (!event.data) {
            fail();
            return;
          }
          settled = true;
          busy = false;
          failures = 0;
          idle = setTimeout(() => {
            worker?.terminate();
            worker = undefined;
          }, idleMs);
          resolve(event.data);
        };
        if (bytes instanceof Uint8Array)
          worker.postMessage(module ? bytes : { bytes, width, height }, [bytes.buffer]);
        else if ("parking" in bytes)
          worker.postMessage(bytes, [bytes.parking.buffer, bytes.bytes.buffer]);
        else if ("verge" in bytes)
          worker.postMessage(bytes, [bytes.verge.buffer]);
        else if ("terrain" in bytes)
          worker.postMessage(bytes, [bytes.terrain.buffer]);
        else worker.postMessage(bytes);
      } catch {
        clearTimeout(timer);
        fail();
      }
    });
  };
}

export function expandPool(Decoder: new () => WorkerLike, limit?: number, timeoutMs = 15000) {
  const cores = typeof navigator === "object" ? (navigator.hardwareConcurrency || 2) : 2;
  const deviceMemory = typeof navigator === "object" ? (navigator as { deviceMemory?: number }).deviceMemory : undefined;
  // Cap worker WASM instances on low-memory devices while saturating desktop cores.
  const count = limit ?? (deviceMemory && deviceMemory <= 4 ? 2 : Math.min(Math.max(cores - 1, 1), 4));
  const slots = Array.from({ length: count }, () => decoder(Decoder, timeoutMs));
  const expand = (module: WebAssembly.Module | null, bytes: Uint8Array | Roadside | Terrain) => {
    for (const slot of slots) {
      const result = slot(module, bytes);
      if (result) return result;
    }
    return undefined;
  };
  return { expand, limit: count };
}
