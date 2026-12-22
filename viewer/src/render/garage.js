// The visitor's own car model: one GLB in this browser, never uploaded.
// localStorage holds about 5 MB of text, so the file goes to IndexedDB.
function store(mode, action) {
  return new Promise((resolve, reject) => {
    const open = indexedDB.open("fsdviz-garage", 1);
    open.onupgradeneeded = () => open.result.createObjectStore("models");
    open.onerror = () => reject(open.error);
    open.onsuccess = () => {
      const db = open.result;
      const tx = db.transaction("models", mode);
      const request = action(tx.objectStore("models"));
      tx.oncomplete = () => { db.close(); resolve(request.result); };
      tx.onabort = tx.onerror = () => { db.close(); reject(tx.error); };
    };
  });
}

export const putModel = (name, bytes, flip) => store("readwrite", (s) => s.put({ name, bytes, flip }, "car"));
export const getModel = () => store("readonly", (s) => s.get("car"));
export const deleteModel = () => store("readwrite", (s) => s.delete("car"));
