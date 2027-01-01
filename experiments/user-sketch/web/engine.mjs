// the same code in Node and in a browser worker: compile a sketch, link it with the archive, run it
import { WASI, File, Directory, OpenFile, ConsoleStdout, PreopenDirectory } from '@bjorn3/browser_wasi_shim';
const enc = new TextEncoder(), dec = new TextDecoder();
const now = () => performance.now();
const PCH = '#include <Arduino.h>\n#include <SimpleFOC.h>\n';
export async function makePch(clang, pack, opt = '-O1') {
  const r = await clang.runClang(['clang++', opt, ...pack.flags.cxx, '-Xclang', '-fno-pch-timestamp', '-x', 'c++-header', 'all.h', '-o', 'all.pch'], { ...pack.headers, 'all.h': PCH }, { stderr: () => {}, stdout: () => {} });
  return r['all.pch'];
}
export async function build(clang, pack, ino, opt = '-O1') {
  const T = {}; let err = '';
  const sink = { stderr: b => { if (b) err += dec.decode(b); } , stdout: () => {} };
  const call = async (name, args, files) => { const t = now(); try { const r = await clang.runClang(args, files, sink); return r; } catch (e) { err += (e.code === undefined ? String(e.stack) : ''); return null; } finally { T[name] = Math.round(now() - t); } };
  const a = await call('compile', ['clang++', opt, ...pack.flags.cxx, '-Dsetup=user_setup', '-Dloop=user_loop', ...(pack.pch ? ['-include-pch', 'all.pch'] : ['-include', 'Arduino.h']), '-x', 'c++', '-c', 'sketch.ino', '-o', 's.o'], { ...pack.headers, ...(pack.pch ? { 'all.h': PCH, 'all.pch': pack.pch } : {}), 'sketch.ino': ino });
  if (!a) return { err, T };
  const b = await call('link', ['clang++', 's.o', 'sim.a', ...pack.flags.link, '-Wl,--gc-sections', '-Wl,--strip-debug', '-lwasi-emulated-signal', '-lwasi-emulated-process-clocks', '-o', 'p.wasm'], { 's.o': a['s.o'], 'sim.a': pack.lib });
  return b ? { wasm: b['p.wasm'], err, T } : { err, T };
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
export const CFG = (o = {}) => Object.entries({ vbus: 12, R: 5, L: 2e-3, kv: 100, pp: 7, J: 1e-4, tc: 0.002, tsim: 3, pin_a: 32, pin_b: 33, pin_c: 25, pin_en: 22, loop_us: 100, ...o }).map(([k, v]) => k + '=' + v).join('\n') + '\n';
export function verdict(r) {
  const rows = r.files['trace.csv'].trim().split('\n').slice(1).map(x => x.split(',').map(Number)), q = rows.slice(-1000);
  const sp = k => Math.max(...q.map(x => x[k])) - Math.min(...q.map(x => x[k]));
  return { speed: +(q.reduce((s, x) => s + x[1], 0) / q.length).toFixed(2), duty: q.at(-1).slice(8, 11), dutySwing: +sp(8).toFixed(3), enabled: q.at(-1)[11], code: r.code };
}
