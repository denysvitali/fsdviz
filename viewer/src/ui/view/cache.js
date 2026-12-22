// One recent replay per browser origin. Only the final transaction publishes
// a cache hit. The generation also invalidates in-flight writers on clear,
// including writers in other tabs. No connection survives a transaction.
function open() {
  return new Promise((resolve, reject) => {
    const r = indexedDB.open("tc-fsd-replay", 1);
    r.onupgradeneeded = () => r.result.createObjectStore("pages");
    r.onerror = () => reject(r.error);
    r.onsuccess = () => resolve(r.result);
  });
}

async function transaction(mode, action) {
  const db = await open();
  try {
    return await new Promise((resolve, reject) => {
      const tx = db.transaction("pages", mode);
      const store = tx.objectStore("pages");
      const meta = store.get("meta");
      let reply;
      meta.onsuccess = () => {
        reply = action(store, meta.result || { generation: 0 });
      };
      tx.oncomplete = () => resolve(reply?.result);
      tx.onabort = () => reject(tx.error);
    });
  } finally {
    db.close();
  }
}

export function inspectCache(key) {
  return transaction("readonly", (_, meta) => ({
    result: { generation: meta.generation, hit: meta.key === key },
  }));
}

async function readPage(key, generation, index) {
  const page = await transaction("readonly", (store, meta) => {
    if (meta.key === key && meta.generation === generation) return store.get(index);
    store.transaction.abort();
  });
  if (page instanceof Uint8Array) return page;
  return globalThis.__FSDVIZ_INFLATE__(page);
}

// Start the next read before handing this one to Wasm. Keep one pending
// page per restore and consume errors even if the reader is abandoned.
export class PageReader {
  constructor(key, generation) {
    this.key = key;
    this.generation = generation;
  }

  read(index, next) {
    const fetch = (i) => readPage(this.key, this.generation, i).catch(() => null);
    const current = this.pending ?? fetch(index);
    this.pending = next == null ? undefined : fetch(next);
    return current;
  }
}

export async function writePage(key, generation, index, bytes, last) {
  let page = bytes;
  const size = bytes.length;
  if (size > 65536 && typeof CompressionStream === "function" && typeof DecompressionStream === "function") {
    const stream = new Blob([bytes]).stream().pipeThrough(new CompressionStream("deflate"));
    const deflate = await new Response(stream).blob();
    if (deflate.size < size) page = { size, deflate };
  }
  await transaction("readwrite", (store, meta) => {
    if (meta.generation !== generation) return store.transaction.abort();
    if (index === 0) {
      store.clear();
      meta = { generation: generation + 1 };
      store.put(meta, "meta");
    }
    store.put(page, index);
    if (last) store.put({ ...meta, key }, "meta");
  });
  return page.deflate?.size ?? size;
}

export function clearCache() {
  return transaction("readwrite", (store, meta) => {
    store.clear();
    store.put({ generation: meta.generation + 1 }, "meta");
  });
}
