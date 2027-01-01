// loads the compiler once and one board at a time, compiles and plays: apart from the page, so that it stays usable and can stop it
import * as E from './engine.mjs'; import { runClang } from './cc/bundle.js';
console.log = console.warn = () => {};  // the WASI shim talks a lot
const say = (k, v) => postMessage({ k, v }), gz = async f => new Uint8Array(await (await self.fetchGz(new URL(f, import.meta.url))).arrayBuffer()), txt = a => new TextDecoder().decode(a);
self.onBytes = n => say('bytes', n);
const packs = {}; let clang;
const load = k => packs[k] ??= (async () => {
  clang ??= runClang(null);
  const [lib, h, pch, flags] = await Promise.all([gz(`boards/${k}/sim.bin`), gz(`boards/${k}/headers.bin`), gz(`boards/${k}/pch.bin`), gz(`boards/${k}/flags.bin`), clang]);
  return { lib, headers: JSON.parse(txt(h)), pch, flags: JSON.parse(txt(flags)) };
})().catch(e => { delete packs[k]; clang = undefined; throw e; });
let last = null;
onmessage = async ({ data: { id, pack, ino, cfg, commands } }) => { const t0 = performance.now(), say2 = (k, v) => say(k, { id, ...v });
  let p; try { p = await load(pack); say2('ready', { ms: performance.now() - t0, cache: self.fromCache }); } catch (e) { return say2('fail', { text: String(e.message || e) }); }
  if (ino === undefined) return;
  try { const key = pack + ino;  // the same program with other wires is not compiled again
    if (last?.key !== key) { say2('step', { text: 'Compilation…' }); const b = await E.build({ runClang }, p, ino); if (!b.wasm) return say2('done', { err: b.err || '?', T: b.T }); last = { key, ...b }; } else last.T = {};
    say2('step', { text: 'Calcul du mouvement…' }); const r = E.result(await E.play(last.wasm, E.CFG(cfg, commands)));
    say2('done', { r, T: last.T, warn: last.err });
  } catch (e) { say2('fail', { text: String(e.stack || e) }); } };
