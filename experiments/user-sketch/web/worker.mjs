// compiles and runs the sketch, so that the page stays usable and can stop it
import * as E from './engine.mjs'; import { runClang } from './cc/bundle.js';
console.log = console.warn = () => {};  // the WASI shim talks a lot
const say = (k, v) => postMessage({ k, v }), gz = async f => new Uint8Array(await (await self.fetchGz(new URL(f, import.meta.url))).arrayBuffer()), txt = a => new TextDecoder().decode(a);
self.onBytes = n => say('bytes', n);
const t0 = performance.now(), ready = (async () => {
  const [lib, h, pch, flags] = await Promise.all([gz('board/sim.bin'), gz('board/headers.bin'), gz('board/pch.bin'), fetch(new URL('board/flags.json', import.meta.url)).then(r => r.json()), runClang(null)]);
  say('ready', Math.round(performance.now() - t0)); return { lib, headers: JSON.parse(txt(h)), pch, flags };
})(); ready.catch(e => say('fail', String(e)));
onmessage = async m => { try {
  const pack = await ready, { ino, cfg } = m.data; say('step', 'Compilation…');
  const b = await E.build({ runClang }, pack, ino); if (!b.wasm) return say('done', { err: b.err, T: b.T });
  say('step', 'Simulation…'); const r = await E.play(b.wasm, E.CFG(cfg));
  const f = r.files, rows = f['trace.csv'].trim().split('\n').slice(1).filter((_, i) => i % 10 === 0).map(x => x.split(',').map(Number));
  say('done', { T: { ...b.T, run: r.ms }, serial: f['serial.log'], events: f['events.csv'], rows, v: f['info.txt'] ? E.verdict(r) : null, crash: r.err });
} catch (e) { say('done', { crash: String(e.stack || e) }); } };
