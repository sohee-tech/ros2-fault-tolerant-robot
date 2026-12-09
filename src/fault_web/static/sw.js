/* Service worker: shows push notifications while the page is closed or the phone is locked.
   It only displays what the server sent and opens the monitor page; it never sends anything to the robot. */
'use strict';

self.addEventListener('install', () => self.skipWaiting());
self.addEventListener('activate', (e) => e.waitUntil(self.clients.claim()));

self.addEventListener('push', (e) => {
  let d;
  try {
    d = e.data ? e.data.json() : {};
  } catch (err) {
    d = {title: 'AMR 알림', body: e.data ? e.data.text() : ''};
  }
  const options = {
    body: d.body || '',
    tag: d.tag || 'amr',
    renotify: !!d.renotify && !!d.tag,
    requireInteraction: !!d.require_interaction,
    icon: '/icon-192.png',
    badge: '/icon-192.png',
    vibrate: [300, 100, 300, 100, 300],
    timestamp: d.ts ? Math.round(d.ts * 1000) : Date.now(),
    data: {url: d.url || '/', id: d.id, incident: d.incident, kind: d.kind},
  };
  e.waitUntil(self.registration.showNotification(d.title || 'AMR 알림', options).then(() =>
    self.clients.matchAll({type: 'window', includeUncontrolled: true}).then((list) =>
      list.forEach((c) => c.postMessage({type: 'push', payload: d})))));
});

self.addEventListener('notificationclick', (e) => {
  e.notification.close();
  const target = new URL((e.notification.data && e.notification.data.url) || '/', self.location.origin).href;
  e.waitUntil(self.clients.matchAll({type: 'window', includeUncontrolled: true}).then((list) => {
    for (const c of list) {
      if (new URL(c.url).origin === self.location.origin && 'focus' in c) {
        return c.focus();
      }
    }
    return self.clients.openWindow(target);
  }));
});

/* The browser may rotate the subscription; register the new one so alerts keep arriving. */
self.addEventListener('pushsubscriptionchange', (e) => {
  e.waitUntil(fetch('/api/push/config', {cache: 'no-store'}).then((r) => r.json()).then((cfg) => {
    const key = Uint8Array.from(atob(cfg.public_key.replace(/-/g, '+').replace(/_/g, '/')), (ch) => ch.charCodeAt(0));
    return self.registration.pushManager.subscribe({userVisibleOnly: true, applicationServerKey: key});
  }).then((sub) => fetch('/api/push/subscribe', {
    method: 'POST', headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({subscription: sub.toJSON(), label: 'renewed'}),
  })));
});
