/* Minimal offline-safe Service Worker: never caches /api/ so robot telemetry stays live. */
self.addEventListener('install', () => self.skipWaiting());
self.addEventListener('activate', (ev) => ev.waitUntil(self.clients.claim()));
self.addEventListener('fetch', (ev) => {
  const url = new URL(ev.request.url);
  if (url.pathname.startsWith('/api/')) return;
  ev.respondWith(fetch(ev.request));
});
