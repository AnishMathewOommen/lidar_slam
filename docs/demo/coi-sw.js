// Makes the demo cross-origin isolated on a static host. GitHub Pages cannot send the
// Cross-Origin-Opener-Policy / Cross-Origin-Embedder-Policy headers that SharedArrayBuffer, and so
// the multi-threaded backend (slam_backend_mt.js), needs; this service worker adds them to the page
// and its workers. index.html registers it only where the page is not isolated already. Other
// requests pass untouched: the page's cross-origin resources (three.js and fzstd from jsDelivr,
// Google Fonts, OpenStreetMap tiles) are served with CORS or Cross-Origin-Resource-Policy, which
// require-corp accepts.
self.addEventListener('install', () => self.skipWaiting());
self.addEventListener('activate', (event) => event.waitUntil(self.clients.claim()));

self.addEventListener('fetch', (event) => {
  const request = event.request;
  if (request.mode !== 'navigate' && request.destination !== 'worker') return;
  event.respondWith(fetch(request).then((response) => {
    if (response.status === 0) return response;
    const headers = new Headers(response.headers);
    headers.set('Cross-Origin-Opener-Policy', 'same-origin');
    headers.set('Cross-Origin-Embedder-Policy', 'require-corp');
    return new Response(response.body, { status: response.status, statusText: response.statusText, headers });
  }));
});
