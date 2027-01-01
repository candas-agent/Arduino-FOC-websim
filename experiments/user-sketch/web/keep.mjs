// fetchGz(url): a base64 gzip file of the page, unpacked. Kept in the browser under its content hash (files.json): downloaded again only when it changes
const root = new URL('.', import.meta.url), files = fetch(new URL('files.json', root), { cache: 'no-cache' }).then(r => r.json());
let got = 0; globalThis.fromCache = true;
const store = (async () => { try { return await caches.open('simplefoc-page'); } catch { return null; } })();
(async () => { const s = await store, f = await files; if (s) for (const k of await s.keys()) { const u = new URL(k.url), p = f[u.pathname.slice(root.pathname.length)]; if (!p || u.search !== '?' + p[0]) await s.delete(k); } })().catch(() => {});
globalThis.fetchGz = async url => {
  const f = (await files)[url.pathname.slice(root.pathname.length)], key = url.href + '?' + f?.[0], s = await store;
  let r = s && await s.match(key).catch(() => null);
  if (!r) { globalThis.fromCache = false; r = await fetch(url); if (!r.ok) throw new Error(url.pathname.split('/').pop() + ' : ' + r.status);
    if (s) { const copy = r.clone(); s.put(key, copy).catch(() => {}); } }  // a full disk is no reason to stop
  let rest = '';
  const count = new TransformStream({ transform(c, x) { got += c.length; globalThis.onBytes?.(got); const t = rest + new TextDecoder().decode(c), n = t.length & ~3; rest = t.slice(n);
    if (n) x.enqueue(Uint8Array.from(atob(t.slice(0, n)), y => y.charCodeAt(0))); } });
  return new Response(r.body.pipeThrough(count).pipeThrough(new DecompressionStream('gzip')), { headers: { 'content-type': 'application/wasm' } });
};
