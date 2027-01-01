import { inflatePage, type CompressedPage } from "./inflate";
import { decoder, expandPool } from "./pool";
import ambulance from "../assets/models/ambulance.glb?url";
import bus from "../assets/models/bus.glb?url";
import construction from "../assets/models/construction.glb?url";
import fire from "../assets/models/fire.glb?url";
import garbage from "../assets/models/garbage.glb?url";
import minivan from "../assets/models/minivan.glb?url";
import pickup from "../assets/models/pickup.glb?url";
import police from "../assets/models/police.glb?url";
import schoolbus from "../assets/models/schoolbus.glb?url";
import sedan from "../assets/models/sedan.glb?url";
import suv from "../assets/models/suv.glb?url";
import sweeper from "../assets/models/sweeper.glb?url";
import truck from "../assets/models/truck.glb?url";
import van from "../assets/models/van.glb?url";
import init, { mapStatus, mount, takeTrace, traceFrames, wasmMemory, type Photo, type TrafficModel } from "../viewer/pkg/fsd_viewer.js";
import { uiBuild } from "./buildInfo";
import "./replay.css";
import "./instruments.css";
import "./routeMap.css";
import "./forecast.css";
import "./ape.css";
import "./timeMachine.css";

/** Bytes of one of `files`, for the viewer's hooks. */
export const fileLoader = <Name extends string>(files: Record<Name, string>, init?: RequestInit) => async (name: Name) => {
  if (!files[name]) return undefined;
  // The dashboard embeds landscape and map textures. Its CSP keeps
  // data URLs out of fetch, so read the bundled bytes directly.
  const url = files[name];
  if (url.startsWith("data:image/webp;base64,")) {
    return Uint8Array.from(atob(url.slice(url.indexOf(",") + 1)), c => c.charCodeAt(0)).buffer;
  }
  const response = await fetch(url, init);
  if (!response.ok) throw new Error(`HTTP ${response.status}`);
  return response.arrayBuffer();
};

const traffic = fileLoader<TrafficModel>({
  carmidsize: sedan, suv, pickuptruck: pickup, smalltruck: van, largetruck: truck, minivan, bus,
  ambulance, police, schoolbus, fire, construction, garbage, sweeper,
});

/** What the new map needs of a page (viewer/src/render/world/page.rs). */
export interface MapHost {
  worker(module: WebAssembly.Module): Worker;
  /** By its path in the repository, through `decodePicture`. */
  picture(module: WebAssembly.Module, name: string): Promise<Uint8Array | undefined>;
}

/** `photo` returns the bytes of a photo in assets/landscape by its name. */
export async function startViewer(wasm: string, Decoder: new () => Worker, photo: (name: Photo) => Promise<ArrayBuffer | undefined>, map?: MapHost) {
  const tile = decoder(Decoder);
  const readers = [decoder(Decoder), decoder(Decoder)];
  const pool = expandPool(Decoder);
  Object.assign(globalThis, {
    __FSDVIZ_TRAFFIC__: traffic,
    __FSDVIZ_PHOTO__: photo,
    __FSDVIZ_UI_BUILD__: uiBuild,
    // The block worker transfers each reply to us. After copying it into
    // Wasm the reader can release it. A host may supply a borrowing decoder.
    __FSDVIZ_EXPAND__: Object.assign(pool.expand, { transfersOutput: true }),
    __FSDVIZ_EXPAND_LIMIT__: pool.limit,
    // Use a free decoder slot. If all are busy the viewer draws locally.
    __FSDVIZ_VERGE__: (module: WebAssembly.Module, verge: Uint8Array<ArrayBuffer>) => pool.expand(module, { verge }),
    __FSDVIZ_TERRAIN__: (module: WebAssembly.Module, terrain: Uint8Array<ArrayBuffer>) => pool.expand(module, { terrain }),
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
    // A paint memory belongs to one viewer. Allocate its worker on the
    // first scan and release it after leaving the parking area.
    __FSDVIZ_PARKING__: typeof OffscreenCanvas === "undefined" ? undefined : () => {
      const run = decoder(Decoder, 15000, 15000);
      return (module: WebAssembly.Module, parking: Uint8Array<ArrayBuffer>, bytes: Uint8Array<ArrayBuffer>, width: number, height: number) =>
        run(module, { parking, bytes, width, height });
    },
    wasmMemory, traceFrames, takeTrace, mapStatus,
    ...(map && { __FSDVIZ_MAP__: map }),
  });
  await init({ module_or_path: wasm });
  return mount;
}
