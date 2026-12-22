import { inflatePage, type CompressedPage } from "./inflate";
import bus from "../assets/models/bus.glb?url";
import minivan from "../assets/models/minivan.glb?url";
import pickup from "../assets/models/pickup.glb?url";
import sedan from "../assets/models/sedan.glb?url";
import suv from "../assets/models/suv.glb?url";
import truck from "../assets/models/truck.glb?url";
import van from "../assets/models/van.glb?url";
import init, { mount, wasmMemory } from "../viewer/pkg/fsd_viewer.js";
import { uiBuild } from "./buildInfo";
import "./replay.css";
import "./instruments.css";
import "./routeMap.css";
import "./forecast.css";
import "./ape.css";
import "./timeMachine.css";

/** Bytes of one of `models`, for the viewer's hooks. */
export const modelLoader = (models: Record<string, string>) => async (name: string) => {
  if (!models[name]) return undefined;
  const response = await fetch(models[name]);
  if (!response.ok) throw new Error(`HTTP ${response.status}`);
  return response.arrayBuffer();
};

// Keyed by the viewer's asset names (viewer/src/render/assets.rs).
const traffic = modelLoader({ carmidsize: sedan, suv, pickuptruck: pickup, smalltruck: van, largetruck: truck, minivan, bus });

function decoder(Decoder: new () => Worker) {
  let worker: Worker | undefined;
  let disabled = false;
  let idle: number | undefined;
  let busy = false;
  return (module: WebAssembly.Module | null, bytes: Uint8Array | CompressedPage, width?: number, height?: number) => {
    // A replacement recording may start while the last block is in flight.
    if (disabled || busy) return;
    window.clearTimeout(idle);
    busy = true;
    return new Promise<Uint8Array>((resolve, reject) => {
      const fail = () => {
        disabled = true;
        worker?.terminate();
        worker = undefined;
        reject(new Error("Decoder worker unavailable"));
      };
      const timer = window.setTimeout(fail, 10000);
      try {
        if (!worker) {
          worker = new Decoder();
          if (module) worker.postMessage(module);
        }
        worker.onerror = worker.onmessageerror = () => {
          window.clearTimeout(timer);
          fail();
        };
        worker.onmessage = (event) => {
          window.clearTimeout(timer);
          busy = false;
          idle = window.setTimeout(() => {
            worker?.terminate();
            worker = undefined;
          }, 3000);
          if (event.data) resolve(event.data);
          else fail();
        };
        if (bytes instanceof Uint8Array)
          worker.postMessage(module ? bytes : { bytes, width, height }, [bytes.buffer]);
        else worker.postMessage(bytes);
      } catch {
        window.clearTimeout(timer);
        fail();
      }
    });
  };
}

export async function startViewer(wasm: string, Decoder: new () => Worker) {
  const tile = decoder(Decoder);
  const readers = [decoder(Decoder), decoder(Decoder)];
  Object.assign(globalThis, {
    __FSDVIZ_TRAFFIC__: traffic,
    __FSDVIZ_UI_BUILD__: uiBuild,
    __FSDVIZ_EXPAND__: decoder(Decoder),
    __FSDVIZ_INFLATE__: (page: CompressedPage) => {
      // Small pages cost more to transfer than to expand locally.
      if (page.size >= 1 << 20) {
        for (const read of readers) {
          const result = read(null, page);
          if (result) return result.catch(() => inflatePage(page));
        }
      }
      return inflatePage(page);
    },
    __FSDVIZ_TILE__: typeof OffscreenCanvas === "undefined" ? undefined :
      (bytes: Uint8Array, width: number, height: number) => tile(null, bytes, width, height),
    wasmMemory,
  });
  await init({ module_or_path: wasm });
  return mount;
}
