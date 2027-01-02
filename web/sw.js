// SPDX-License-Identifier: AGPL-3.0-only
// Material Simulator 8.0 COOP/COEP + Offline-First PWA Service Worker
// Injects Cross-Origin-Opener-Policy & Cross-Origin-Embedder-Policy headers on same-origin
// navigations and WASM pthread worker scripts (matching DriveSim / Progressive Engine fs::ThreadPool)
// so SharedArrayBuffer & Emscripten pthreads work natively on GitHub Pages.
const CACHE_NAME = "material-simulator-v10-coi-158";
const CORE_ASSETS = [
  "./",
  "./index.html",
  "./styles.css?v=29",
  "./app.js?v=162",
  "./webgpu_mpm_compute.js?v=28",
  "./quasiray_webgpu.js?v=161",
  "./physics_audio.js?v=28",
  "./finish_webm.js?v=1",
  "./hp_worker.js",
  "./manifest.webmanifest",
  "./l10n/ui/en.json",
  "./l10n/ui/ru.json"
];

function withCoiHeaders(resp) {
  if (!resp || resp.status === 0 || resp.status === 204 || resp.status === 205 || resp.status === 304) {
    return resp;
  }
  const headers = new Headers(resp.headers);
  headers.set("Cross-Origin-Opener-Policy", "same-origin");
  headers.set("Cross-Origin-Embedder-Policy", "require-corp");
  headers.set("Cross-Origin-Resource-Policy", "cross-origin");
  return new Response(resp.body, {
    status: resp.status,
    statusText: resp.statusText,
    headers,
  });
}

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
  const req = event.request;
  if (req.method !== "GET") return;
  if (req.cache === "only-if-cached" && req.mode !== "same-origin") return;

  let url;
  try {
    url = new URL(req.url);
  } catch (_) {
    return;
  }
  if (url.origin !== self.location.origin) return;

  const needsCoi =
    req.mode === "navigate" ||
    req.destination === "worker" ||
    req.destination === "sharedworker" ||
    /\/(?:ms_physics_mt|pe_3d_viewport)(?:\.worker)?\.js$/.test(url.pathname);

  event.respondWith(
    fetch(req)
      .then((resp) => {
        if (resp && resp.status === 200 && resp.type === "basic" && !needsCoi) {
          const copy = resp.clone();
          caches.open(CACHE_NAME).then((c) => c.put(req, copy)).catch(() => {});
        }
        return needsCoi ? withCoiHeaders(resp) : resp;
      })
      .catch(() => caches.match(req).then((cached) => (needsCoi && cached ? withCoiHeaders(cached) : cached)))
  );
});
