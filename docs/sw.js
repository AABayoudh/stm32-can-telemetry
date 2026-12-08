// Service worker: keeps the app shell available even when the connection is poor.
// Strategy: network first (you always get the newest page), cache as a fallback.
// MQTT data goes through a WebSocket, which a service worker never touches.
const CACHE = 'telemetry-v1';          // Change this name (v2, v3...) to force an update on phones
const SHELL = [
  './', './index.html', './manifest.json', './icon-192.png', './icon-512.png',
  'https://cdn.jsdelivr.net/npm/mqtt@5.10.1/dist/mqtt.min.js'
];

self.addEventListener('install', (e) => {
  e.waitUntil(caches.open(CACHE).then((c) => c.addAll(SHELL)));
  self.skipWaiting();                  // Activate the new version immediately
});

self.addEventListener('activate', (e) => {
  e.waitUntil(
    caches.keys().then((keys) => Promise.all(keys.filter((k) => k !== CACHE).map((k) => caches.delete(k))))
  );
  self.clients.claim();
});

self.addEventListener('fetch', (e) => {
  if (e.request.method !== 'GET') return;
  e.respondWith(
    fetch(e.request)
      .then((res) => {
        const copy = res.clone();
        caches.open(CACHE).then((c) => c.put(e.request, copy));   // Refresh the cached copy
        return res;
      })
      .catch(() => caches.match(e.request))                       // Offline: use the cached copy
  );
});
