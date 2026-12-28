// Keeps the app's own files so it opens without network. Never touches commands, status or pictures from the robot.
const NAME = "neo-app", FILES = ["/", "/app.css", "/app.js", "/faces.js", "/wifi.js", "/az.js", "/lang.js", "/twin.js", "/figure.js", "/three.js", "/go2.bin", "/human.bin", "/manifest.webmanifest", "/icon-192.png", "/logo.webp", "/scene.webp", "/neo-stand.webp", "/font-latin.woff2"];
async function own(t) {                              // an alert in the language of the app: lang.js keeps that in "neo-lang"
  try { const r = await (await caches.open("neo-lang")).match("/lang"); if (!r || await r.text() !== "az") return t;
    const c = await caches.open(NAME), src = await Promise.all(["/az.js", "/lang.js"].map(async f => (await c.match(f)).text()));
    const w = { AZ: "" }; new Function("self", "window", "localStorage", "navigator", "document", "caches", "MutationObserver", src.join("\n"))(w, w, { getItem: () => "az" }, {}, {}, caches, undefined); return w.tr(t); } catch (_) { return t; }
}
self.addEventListener("install", e => { self.skipWaiting(); e.waitUntil(caches.open(NAME).then(c => c.addAll(FILES))); });
self.addEventListener("activate", e => e.waitUntil(self.clients.claim()));
self.addEventListener("fetch", e => {
  const u = new URL(e.request.url);
  if (e.request.method !== "GET" || u.origin !== location.origin || !FILES.includes(u.pathname)) return;
  e.respondWith((async () => {                      // new version if the robot answers within 2 s, else the kept one
    const c = await caches.open(NAME);
    try {
      const r = await fetch(e.request, { signal: AbortSignal.timeout(2000) });
      if (r.ok) c.put(u.pathname, r.clone());
      return r;
    } catch (_) { return (await c.match(u.pathname)) || Response.error(); }
  })());
});
self.addEventListener("push", e => {
  let d = {}; try { d = e.data.json(); } catch (_) { }
  e.waitUntil(own(d.body || "").then(b => self.registration.showNotification(d.title || "Neo", { body: b, tag: d.tag || "neo", icon: "/icon-192.png", requireInteraction: !!d.urgent })));
});
self.addEventListener("notificationclick", e => { e.notification.close();
  e.waitUntil(self.clients.matchAll({ type: "window" }).then(w => w.length ? w[0].focus() : self.clients.openWindow("/"))); });
