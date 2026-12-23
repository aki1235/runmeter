// アプリ本体を端末に保存し、電波がなくても起動できるようにする。
// 地図の画像（OpenStreetMap）はここでは保存しない。アプリを更新したら VERSION を上げる。
const VERSION = 'runmeter-v3';
const WAIT_MS = 3000; // 電波が弱いとき、これ以上は待たずに保存しておいたもので開く
const FILES = [
  './',
  'index.html',
  'style.css',
  'app.js',
  'manifest.webmanifest',
  'vendor/leaflet/leaflet.js',
  'vendor/leaflet/leaflet.css',
  'icons/icon-180.png',
  'icons/icon-192.png',
  'icons/icon-512.png',
];

self.addEventListener('install', (e) => {
  e.waitUntil(caches.open(VERSION).then((c) => c.addAll(FILES.map((f) => new Request(f, { cache: 'reload' })))).then(() => self.skipWaiting()));
});

self.addEventListener('activate', (e) => {
  e.waitUntil(
    caches.keys()
      .then((keys) => Promise.all(keys.filter((k) => k !== VERSION).map((k) => caches.delete(k))))
      .then(() => self.clients.claim()),
  );
});

self.addEventListener('fetch', (e) => {
  const url = new URL(e.request.url);
  if (e.request.method !== 'GET' || url.origin !== location.origin) return;
  // まずネットから最新を取り、つながらないか遅いときは保存しておいたものを使う
  let stored;
  const net = fetch(e.request).then((res) => {
    if (res.ok) { const copy = res.clone(); stored = caches.open(VERSION).then((c) => c.put(e.request, copy)); }
    return res;
  });
  e.waitUntil(net.then(() => stored).catch(() => {}));
  const saved = () => caches.match(e.request, { ignoreSearch: true })
    .then((r) => r || (e.request.mode === 'navigate' ? caches.match('index.html') : undefined));
  const slow = new Promise((resolve) => setTimeout(resolve, WAIT_MS));
  e.respondWith(
    Promise.race([net.then((res) => (res.ok ? res : null), () => null), slow])
      .then((res) => res || saved().then((r) => r || net)),
  );
});
