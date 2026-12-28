// v5 フォルダのサイトはトップへ移した。端末に残っている古い登録を外す
self.addEventListener('install', () => self.skipWaiting());
self.addEventListener('activate', e => e.waitUntil(self.registration.unregister()));
