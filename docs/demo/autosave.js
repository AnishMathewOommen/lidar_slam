// The work kept in this browser (IndexedDB), to carry on after the tab was closed: the last project
// zip (project.js) with its title, when it was kept and its point count. One entry; nothing leaves
// the device. Every call resolves to null (or false) where IndexedDB is not available (private
// browsing in some browsers), so the page goes on without it.

const DB = 'lidarslam-demo', STORE = 'autosave', KEY = 'last';

function open() {
  return new Promise((resolve) => {
    if (typeof indexedDB === 'undefined') { resolve(null); return; }
    let request;
    try { request = indexedDB.open(DB, 1); } catch { resolve(null); return; }
    request.onupgradeneeded = () => request.result.createObjectStore(STORE);
    request.onsuccess = () => resolve(request.result);
    request.onerror = () => resolve(null);
    request.onblocked = () => resolve(null);
  });
}

async function run(mode, action) {
  const db = await open();
  if (!db) return null;
  return new Promise((resolve) => {
    const tx = db.transaction(STORE, mode);
    const request = action(tx.objectStore(STORE));
    tx.oncomplete = () => { db.close(); resolve(request.result ?? true); };
    tx.onerror = tx.onabort = () => { db.close(); resolve(null); };
  });
}

// {bytes: Uint8Array (the project zip), title, saved (ISO time), points}; true once kept.
export const keepWork = (entry) => run('readwrite', (store) => store.put(entry, KEY));
// The kept entry, or null.
export const keptWork = () => run('readonly', (store) => store.get(KEY)).then((v) => (v && v.bytes ? v : null));
export const forgetWork = () => run('readwrite', (store) => store.delete(KEY));
