// What the new map needs of a page (viewer/src/render/world/page.rs): its
// pictures, and a worker that unpacks them and the tiles.
import asphalt from "../public/riva/asphalt.webp?url";
import bark from "../assets/landscape/bark.webp?url";
import facades from "../assets/landscape/facades.webp?url";
import hills from "../assets/landscape/hills.webp?url";
import leaves from "../assets/landscape/leaves.webp?url";
import turf from "../assets/landscape/turf.webp?url";
import Unpacker from "./map.worker?worker";
import { fileLoader, type MapHost } from "./viewer";

/** PICTURES in crates/map-render. */
const files = fileLoader<string>({
  "assets/landscape/leaves.webp": leaves, "assets/landscape/bark.webp": bark, "public/riva/asphalt.webp": asphalt,
  "assets/landscape/facades.webp": facades, "assets/landscape/turf.webp": turf, "assets/landscape/hills.webp": hills,
}, { priority: "low" });

const open = (module: WebAssembly.Module) => {
  const made = new Unpacker();
  made.postMessage(module);
  return made;
};

/** Bytes unpacked after which a worker has grown for good. */
const HEAVY = 60 << 20;

/** Looks like one worker that unpacks tiles. Its memory only grows, so an idle
 * one goes, and the next message gets another. */
class Resting extends EventTarget {
  onmessage: ((event: MessageEvent) => void) | null = null;
  onerror: ((event: Event) => void) | null = null;
  #module: WebAssembly.Module;
  #inner?: Worker;
  #open = 0;
  #bytes = 0;
  #idle?: ReturnType<typeof setTimeout>;

  constructor(module: WebAssembly.Module) {
    super();
    this.#module = module;
  }

  postMessage(message: Uint8Array, transfer: Transferable[]) {
    clearTimeout(this.#idle);
    if (!this.#inner) {
      this.#inner = open(this.#module);
      this.#inner.onmessage = (event) => {
        this.#bytes += event.data?.length ?? 0;
        if (--this.#open === 0) {
          // After much work at once, else when nothing comes for a while.
          if (this.#bytes > HEAVY) this.#drop();
          else this.#idle = setTimeout(() => this.#drop(), 1500);
        }
        this.onmessage?.(event);
      };
      this.#inner.onerror = (event) => this.onerror?.(event);
    }
    this.#open++;
    this.#inner.postMessage(message, transfer);
  }

  terminate() {
    clearTimeout(this.#idle);
    this.#drop();
  }

  #drop() {
    this.#inner?.terminate();
    this.#inner = undefined;
    this.#open = this.#bytes = 0;
  }
}

const worker = (module: WebAssembly.Module) => new Resting(module) as unknown as Worker;

let queue: Promise<unknown> = Promise.resolve();
let unpacking: Worker | undefined;
/** One after the other, all in one worker that goes once it is idle. */
const picture: MapHost["picture"] = async (module, name) => {
  const file = await files(name);
  if (!file) return;
  const reply = queue.then(() => new Promise<Uint8Array>((resolve, reject) => {
    const to = (unpacking ??= open(module));
    to.onmessage = ({ data }) => resolve(data);
    to.onerror = reject;
    to.postMessage({ name, picture: new Uint8Array(file) }, [file]);
  }));
  const last = (queue = reply.catch(() => {}).then(() => {
    if (queue !== last) return;
    unpacking?.terminate();
    unpacking = undefined;
  }));
  return reply;
};

export const map: MapHost = { worker, picture };
