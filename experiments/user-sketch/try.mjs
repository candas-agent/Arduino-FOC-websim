// node try.mjs <pack> [<sketch file or name of sk/>,...] [key=value or "0.5 T2",...]: sketches in Node with the code of the page, and what the page says of them
import fs from 'fs'; import * as clang from '@yowasp/clang'; import { build, play, CFG, result } from './web/engine.mjs'; import { readSketch, wiring } from './web/sketch.mjs'; import { explain } from './web/explain.mjs'; import { MOTORS, motorCfg } from './web/motors.mjs';
console.warn = () => {}; const log = console.log; console.log = () => {};  // the WASI shim talks a lot
const [d, list, ...more] = process.argv.slice(2), j = f => JSON.parse(fs.readFileSync(d + '/' + f)), b = f => new Uint8Array(fs.readFileSync(d + '/' + f)), board = /esp32/.test(d) ? 'esp32' : 'generic';
const pack = { headers: j('headers.json'), flags: j('flags.json'), lib: b('sim.a'), pch: b('all.pch') }, over = Object.fromEntries(more.filter(x => x.includes('=')).map(x => x.split('='))), commands = more.filter(x => !x.includes('=')).map(x => { const i = x.indexOf(' '); return [+x.slice(0, i), x.slice(i + 1)]; });
const motor = over.motor || 'gimbal'; delete over.motor;
const raw = process.env.V, lang = process.env.PAGE_LANG || 'en';
for (const s of (list || fs.readdirSync(new URL('sk', import.meta.url)).map(x => x.slice(0, -4)).join()).split(',')) {
  const ino = fs.readFileSync(s.endsWith('.ino') ? s : new URL(`sk/${s}.ino`, import.meta.url), 'utf8'), sk = readSketch(ino, board), w = wiring(sk, board, lang), wire = { ...w.w, ...over }, t0 = Date.now();
  const x = await build(clang, pack, ino); log('=====', s.split('/').pop(), JSON.stringify(wire));
  const r = x.wasm ? result(await play(x.wasm, CFG({ ...motorCfg(motor), ...wire }, commands))) : null;
  for (const m of explain({ ino, sk, what: w.what, wire, fixed: over, err: x.err, r, board, commands, motor: MOTORS[motor], lang })) log(`[${m.kind}] ${m.title} — ${m.text}`);
  if (raw && x.err) log(x.err.slice(0, 1200));
  if (r) log(`${Date.now() - t0} ms, setup ${r.setup} s, exit ${r.exit}, ${r.events}`, r.crash.slice(0, 400), process.env.V ? r.serial : '');
}
