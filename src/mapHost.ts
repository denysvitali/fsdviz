// What the new map needs of a page (viewer/src/render/world/page.rs): its
// pictures, and a worker that unpacks them and the tiles.
import ground from "../assets/landscape/ground.webp?url";
import bark from "../assets/landscape/bark.webp?url";
import facades from "../assets/landscape/facades.webp?url";
import hills from "../assets/landscape/hills.webp?url";
import leaves from "../assets/landscape/leaves.webp?url";
import relief from "../assets/landscape/relief.webp?url";
import shops from "../assets/landscape/shops.webp?url";
import turf from "../assets/landscape/lawn.webp?url";
import Unpacker from "./map.worker?worker";
import { fileLoader, type MapHost } from "./viewer";

/** PICTURES in crates/map-render. */
const files = fileLoader<string>({
  "assets/landscape/leaves.webp": leaves, "assets/landscape/bark.webp": bark, "assets/landscape/ground.webp": ground,
  "assets/landscape/facades.webp": facades, "assets/landscape/lawn.webp": turf, "assets/landscape/hills.webp": hills,
  "assets/landscape/relief.webp": relief, "assets/landscape/shops.webp": shops,
}, { priority: "low" });

const open = (module: WebAssembly.Module) => {
  const made = new Unpacker();
  made.postMessage(module);
  return made;
};

/** Bytes in or out for which a worker has grown a lot, and for good. */
const HEAVY = [1 << 20, 5 << 20];

/** Looks like one worker that unpacks tiles. Its memory only grows, so it goes
 * after a heavy tile and when idle, and the next message gets another. */
class Resting extends EventTarget {
  onmessage: ((event: MessageEvent) => void) | null = null;
  onerror: ((event: Event) => void) | null = null;
  #module: WebAssembly.Module;
  #inner?: Worker;
  #jobs: [Uint8Array, Transferable[]][] = [];
  #busy = false;
  #heavy = false;
  #idle?: ReturnType<typeof setTimeout>;

  constructor(module: WebAssembly.Module) {
    super();
    this.#module = module;
  }

  postMessage(...job: [Uint8Array, Transferable[]]) {
    this.#jobs.push(job);
    this.#next();
  }

  terminate() {
    this.#jobs = [];
    this.#drop();
  }

  #next() {
    if (this.#busy) return;
    clearTimeout(this.#idle);
    const job = this.#jobs.shift();
    if (!job) {
      this.#idle = setTimeout(() => this.#drop(), 1500);
      return;
    }
    if (!this.#inner) {
      this.#inner = open(this.#module);
      this.#inner.onmessage = (event) => {
        const next = () => {
          this.#busy = false;
          this.#next();
        };
        if (this.#heavy || event.data?.length > HEAVY[1]) {
          this.#drop();
          // Two at once would take the memory twice.
          setTimeout(next, 100);
        } else next();
        this.onmessage?.(event);
      };
      this.#inner.onerror = (event) => this.onerror?.(event);
    }
    this.#busy = true;
    this.#heavy = job[0].length > HEAVY[0];
    this.#inner.postMessage(...job);
  }

  #drop() {
    clearTimeout(this.#idle);
    this.#inner?.terminate();
    this.#inner = undefined;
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
