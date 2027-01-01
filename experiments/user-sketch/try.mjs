// node try.mjs <out dir> [<sketch>,...]: the sketches of web/sk in Node, with the code of the page
import fs from 'fs'; import * as clang from '@yowasp/clang'; import { build, play, CFG, verdict } from './web/engine.mjs';
console.warn = () => {}; const log = console.log; console.log = () => {};  // the WASI shim talks a lot
const d = process.argv[2], j = f => JSON.parse(fs.readFileSync(d + '/' + f)), b = f => new Uint8Array(fs.readFileSync(d + '/' + f));
const pack = { headers: j('headers.json'), flags: j('flags.json'), lib: b('sim.a'), pch: b('all.pch') };
for (const s of (process.argv[3] || 'old,fixed,wrong_en,no_init,input_only_pins,typo').split(',')) {
  const x = await build(clang, pack, fs.readFileSync(new URL(`web/sk/${s}.ino`, import.meta.url), 'utf8')); log('=====', s, JSON.stringify(x.T), x.wasm?.length);
  if (!x.wasm) { log(x.err.slice(0, 1500)); continue; }
  const r = await play(x.wasm, CFG()); log(r.ms + ' ms', r.err.slice(0, 800));
  if (r.files['info.txt']) log(r.files['serial.log'].trim(), '\n', JSON.stringify(verdict(r)), r.files['events.csv'].split('\n').slice(1).join('\n'));
}
