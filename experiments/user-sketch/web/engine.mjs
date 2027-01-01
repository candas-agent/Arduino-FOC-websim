// the same code in Node and in a browser worker: compile a sketch, link it with the archive, run it
import { WASI, File, Directory, OpenFile, ConsoleStdout, PreopenDirectory } from '@bjorn3/browser_wasi_shim';
const enc = new TextEncoder(), dec = new TextDecoder();
const now = () => performance.now();
const PCH = '#include <Arduino.h>\n#include <SimpleFOC.h>\n#ifndef SERIAL_8N1\n#define SERIAL_8N1 0\n#endif\n';
export async function makePch(clang, pack, opt = '-O1') {
  const r = await clang.runClang(['clang++', opt, ...pack.flags.cxx, '-Xclang', '-fno-pch-timestamp', '-x', 'c++-header', 'all.h', '-o', 'all.pch'], { ...pack.headers, 'all.h': PCH }, { stderr: () => {}, stdout: () => {} });
  return r['all.pch'];
}
export async function build(clang, pack, ino, opt = '-O1') {
  const T = {}; let err = '';
  const sink = { stderr: b => { if (b) err += dec.decode(b); } , stdout: () => {} };
  const call = async (name, args, files) => { const t = now(); try { const r = await clang.runClang(args, files, sink); return r; } catch (e) { err += (e.code === undefined ? String(e.stack) : ''); return null; } finally { T[name] = Math.round(now() - t); } };
  const compile = text => call('compile', ['clang++', opt, ...pack.flags.cxx, '-Dsetup=user_setup', '-Dloop=user_loop', ...(pack.pch ? ['-include-pch', 'all.pch'] : ['-include', 'Arduino.h']), '-x', 'c++', '-c', 'sketch.ino', '-o', 's.o'], { ...pack.headers, ...(pack.pch ? { 'all.h': PCH, 'all.pch': pack.pch } : {}), 'sketch.ino': text });
  let a = await compile(ino);
  // the Arduino IDE declares the functions of a sketch before their use; done here only when it is needed
  if (!a && /use of undeclared identifier/.test(err)) { const p = prototypes(ino, err); if (p) { const first = err; err = ''; a = await compile(p); if (!a) err = first; } }
  if (!a) return { err, T };
  const b = await call('link', ['clang++', 's.o', 'sim.a', ...pack.flags.link, '-Wl,--gc-sections', '-Wl,--strip-debug', '-lwasi-emulated-signal', '-lwasi-emulated-process-clocks', '-o', 'p.wasm'], { 's.o': a['s.o'], 'sim.a': pack.lib });
  return b ? { wasm: b['p.wasm'], err, T } : { err, T };
}
export function prototypes(ino, err) {
  const want = new Set([...err.matchAll(/use of undeclared identifier '(\w+)'/g)].map(m => m[1])), defs = [];
  const re = /^([A-Za-z_][\w:<>*& \t]*?[\s*&])(\w+)[ \t]*\(([^;{}()]*)\)\s*\{/gm; let first = -1;
  for (const m of ino.matchAll(re)) { if (/^(else|return|if|for|while|switch)\b/.test(m[1])) continue; if (first < 0) first = m.index; if (want.has(m[2])) defs.push(`${m[1].trim()} ${m[2]}(${m[3].replace(/=[^,]*/g, '')});`); }
  if (!defs.length) return null;
  return ino.slice(0, first) + defs.join(' ') + `\n#line ${ino.slice(0, first).split('\n').length} "sketch.ino"\n` + ino.slice(first);
}
export async function play(wasm, cfg) {
  const t = now(), dir = new Map([['s.cfg', new File(enc.encode(cfg))], ['out', new Directory(new Map())]]); let err = '';
  const w = new WASI(['sim', '/s.cfg', '/out'], [], [new OpenFile(new File([])), ConsoleStdout.lineBuffered(x => err += x + '\n'), ConsoleStdout.lineBuffered(x => err += x + '\n'), new PreopenDirectory('/', dir)]);
  const m = await WebAssembly.compile(wasm); let code;
  const i = await WebAssembly.instantiate(m, { wasi_snapshot_preview1: w.wasiImport });
  try { code = w.start(i); } catch (e) { err += e.stack; }
  const files = {}; for (const [k, v] of dir.get('out').contents) files[k] = dec.decode(v.data);
  return { code, err, files, ms: Math.round(now() - t) };
}
export const CFG = (o, commands = []) => Object.entries({ tsim: 3, loop_us: 100, setup_max: 20, ...o }).map(([k, v]) => k + '=' + v).join('\n') + '\n' + commands.map(([t, c]) => `@${t} ${c}\n`).join('');
// trace.csv as columns of numbers, every sample (1 ms)
export const COLS = ['t', 'w', 'angle', 'id', 'iq', 'ia', 'ib', 'ic', 'da', 'db', 'dc', 'en'];
export function result(r) {
  const f = r.files, rows = (f['trace.csv'] || '').trim().split('\n').slice(1), info = Object.fromEntries((f['info.txt'] || '').trim().split('\n').map(x => x.split('=')));
  const c = Object.fromEntries(COLS.map(k => [k, new Float32Array(rows.length)]));
  rows.forEach((x, i) => x.split(',').forEach((v, k) => { if (COLS[k]) c[COLS[k]][i] = +v; }));
  const events = (f['events.csv'] || '').trim().split('\n').slice(1).map(x => x.split(',')[0]);
  return { c, n: rows.length, setup: +(info.t_setup ?? -1), exit: +(info.exit ?? r.code), events, serial: f['serial.log'] || '', crash: info.exit === undefined ? r.err : '', ms: r.ms };
}
