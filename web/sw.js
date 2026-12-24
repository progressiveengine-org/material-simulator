// SPDX-License-Identifier: AGPL-3.0-only
// Material Simulator 5.0 Offline-First PWA Service Worker
const CACHE_NAME = "material-simulator-v5-offline-21";
const CORE_ASSETS = [
  "./",
  "./index.html",
  "./styles.css?v=18",
  "./app.js?v=21",
  "./webgpu_mpm_compute.js?v=21",
  "./physics_audio.js?v=21",
  "./hp_worker.js",
  "./manifest.webmanifest",
  "./l10n/ui/en.json",
  "./l10n/ui/ru.json"
];

self.addEventListener("install", (event) => {
  event.waitUntil(
    caches.open(CACHE_NAME).then((cache) => cache.addAll(CORE_ASSETS).catch(() => {}))
  );
  self.skipWaiting();
});

self.addEventListener("activate", (event) => {
  event.waitUntil(
    caches.keys().then((keys) =>
      Promise.all(keys.filter((k) => k !== CACHE_NAME).map((k) => caches.delete(k)))
    )
  );
  self.clients.claim();
});

self.addEventListener("fetch", (event) => {
  if (event.request.method !== "GET") return;
  event.respondWith(
    fetch(event.request)
      .then((resp) => {
        if (resp && resp.status === 200 && resp.type === "basic") {
          const copy = resp.clone();
          caches.open(CACHE_NAME).then((c) => c.put(event.request, copy)).catch(() => {});
        }
        return resp;
      })
      .catch(() => caches.match(event.request))
  );
});
