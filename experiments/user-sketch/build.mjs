// node build.mjs <library> <simulator checkout> <out dir> [<prepared ESP-IDF copy of the simulator>] [part/parts]
// The library, the simulator and, with the last argument, the simulated ESP32 as one WebAssembly archive (sim.a), the headers that a
// sketch needs (headers.json) and its compiler flags (flags.json). Compiled by the same Clang that runs in the page.
import fs from 'fs'; import path from 'path'; import os from 'os'; import { fork } from 'child_process'; import { tree, run } from './cc.mjs';
import { runLLVM, runClang } from '@yowasp/clang'; import { makePch } from './web/engine.mjs';
const here = path.dirname(new URL(import.meta.url).pathname), [lib, root, out, idf, share] = process.argv.slice(2), esp = idf && idf !== '-';
const [part, parts] = share ? share.split('/').map(Number) : [-1, os.cpus().length];
const sim = root + '/sim', text = new TextDecoder(), bytes = new TextEncoder(), c = 'idf/components/';
const files = { lib: tree(lib + '/src', p => /\.(h|hpp|cpp)$/.test(p)), sim: tree(sim, p => /\.(h|cpp)$/.test(p)), compat: tree(here + '/compat'), board: { 'board.cpp': bytes.encode(fs.readFileSync(here + '/board.cpp', 'utf8')) } };
if (esp) files.idf = tree(idf, p => /\.(h|c)$/.test(p) && !/esp32s3/.test(p));
// what sketches of users call and the examples of the library do not
files.sim.arduino['Wire.h'] = bytes.encode(fs.readFileSync(here + '/Wire.h', 'utf8'));
const put = (f, from, to) => { const t = text.decode(files.sim.arduino[f]); if (!t.includes(from)) throw new Error(f + ': ' + from); files.sim.arduino[f] = bytes.encode(t.replace(from, () => to)); };
put('Arduino.h', '#include <string>', '#include <string>\n#include <stdarg.h>');
put('Arduino.h', '  virtual const char* newline() const', `  int printf(const char* f, ...) __attribute__((format(printf, 2, 3))) { char b[512]; va_list v; va_start(v, f); const int n = vsnprintf(b, sizeof b, f, v); va_end(v); print(b); return n; }
  virtual const char* newline() const`);
put('Arduino.h', '  void begin(unsigned long, int = 0) {}', `  void begin(unsigned long = 115200, int = 0, int = -1, int = -1) {}
  void setRxBufferSize(int) {}
  String readStringUntil(char e) { String s; for (int c; (c = read()) >= 0 && c != e;) s.s += (char)c; return s; }
  String readString() { return readStringUntil(0); }
  float parseFloat() { return (float)atof(readStringUntil('\\n').c_str()); }
  long parseInt() { return atol(readStringUntil('\\n').c_str()); }`);
put('Arduino.h', '  unsigned length() const', `  float toFloat() const { return (float)atof(s.c_str()); }
  long toInt() const { return atol(s.c_str()); }
  char charAt(unsigned i) const { return i < s.size() ? s[i] : 0; }
  char operator[](unsigned i) const { return charAt(i); }
  bool operator==(const String& o) const { return s == o.s; }
  bool operator!=(const String& o) const { return s != o.s; }
  int indexOf(const String& x, unsigned from = 0) const { const auto p = s.find(x.s, from); return p == std::string::npos ? -1 : (int)p; }
  int indexOf(char x, unsigned from = 0) const { const auto p = s.find(x, from); return p == std::string::npos ? -1 : (int)p; }
  String substring(unsigned a, unsigned b = ~0u) const { return a < s.size() ? String(s.substr(a, b == ~0u ? std::string::npos : b - a)) : String(); }
  bool startsWith(const String& x) const { return s.compare(0, x.s.size(), x.s) == 0; }
  void trim() { while (!s.empty() && isspace((unsigned char)s.back())) s.pop_back(); size_t i = 0; while (i < s.size() && isspace((unsigned char)s[i])) i++; s.erase(0, i); }
  unsigned length() const`);
// the file system of the compiler does not follow two '..' in one path: these includes are written from the top
const has = p => { let o = files; for (const k of p.split('/')) o = o?.[k]; return o instanceof Uint8Array; };
(function flat(o, dir) { for (const [k, v] of Object.entries(o)) { if (!(v instanceof Uint8Array)) { flat(v, dir + k + '/'); continue; }
  const t = text.decode(v), n = t.replace(/(#\s*include\s*")([^"]*\.\.\/[^"]+)"/g, (m, a, f) => { const p = path.posix.normalize(dir + f); return has(p) ? a + p + '"' : m; });
  if (n !== t) o[k] = bytes.encode(n); } })(files, '');
const idfInc = ['esp_driver_mcpwm/include', 'esp_driver_ledc/include', 'esp_driver_gpio/include', 'soc/esp32/include', 'soc/esp32/register', 'soc/include', 'hal/esp32/include', 'hal/include', 'hal/platform_port/include', 'esp_common/include', 'esp_hw_support/include', 'esp_rom/esp32/include', 'esp_rom/include'].map(x => '-I' + c + x);
const common = ['-ffp-contract=off', '-DARDUINO=10800', '-w', '-D_WASI_EMULATED_SIGNAL', '-D_WASI_EMULATED_PROCESS_CLOCKS', '-I.'];
const gen = ['-Isim/arduino', '-Isim/model', '-Isim/stm32', '-Ilib'];
const own = esp ? ['-Isim/esp32', '-Isim/esp32/idf', '-Isim/arduino', ...idfInc, '-Isim/model', '-Ilib', '-DSIM_BOARD="esp32"', '-DSIM_ESP32', '-DARDUINO_ARCH_ESP32', '-fpermissive', '-Wno-narrowing', '-Wno-incompatible-pointer-types', '-Wno-int-conversion'] : gen;
const cxx = ['-std=gnu++17', '-fno-exceptions'], list = [];
(function walk(d) { for (const e of fs.readdirSync(d, { withFileTypes: true })) { const p = path.join(d, e.name);
  if (e.isDirectory()) walk(p); else if (p.endsWith('.cpp') && (!p.includes('hardware_specific') || p.endsWith('generic_mcu.cpp') || esp && p.includes('/esp32/'))) list.push(['lib/' + path.relative(lib + '/src', p), [...cxx, ...own]]); } })(lib + '/src');
const hal = [...cxx, ...gen, '-Icompat', '-include', 'compat/compat.h', ...(esp ? ['-DSIM_MCU'] : [])];
list.unshift(['sim/hal.cpp', hal], ['sim/model/plant.cpp', hal], ['sim/model/stepper.cpp', hal], ['board/board.cpp', [...cxx, ...own]]);
if (esp) { list.push(['sim/esp32/mcu.cpp', [...cxx, ...own]]);
  for (const s of [...['timer', 'oper', 'cmpr', 'gen', 'com'].map(x => `esp_driver_mcpwm/src/mcpwm_${x}.c`), 'hal/mcpwm_hal.c', 'soc/esp32/mcpwm_periph.c', 'soc/esp32/gpio_periph.c']) list.push([c + s, ['-x', 'c', '-std=gnu17', '-Icompat', ...own]]); }
if (part >= 0) {
  let bad = 0;
  for (const [f, more] of list.filter((_, i) => i % parts === part)) {
    const o = f.replace(/[\/.]/g, '_') + '.o', r = await run([more.includes('c') ? 'clang' : 'clang++', '-O2', '-ffunction-sections', ...common, ...more, '-c', f, '-o', o], files);
    if (r.out?.[o]) fs.writeFileSync(out + '/o/' + o, r.out[o]); else { bad++; console.log('FAIL', f, r.fail, r.err.slice(0, 1500)); }
  }
  process.exit(bad ? 1 : 0);
}
fs.rmSync(out, { recursive: true, force: true }); fs.mkdirSync(out + '/o', { recursive: true });
const codes = await Promise.all([...Array(parts).keys()].map(i => new Promise(ok => fork(import.meta.filename, [lib, root, out, idf || '-', i + '/' + parts]).on('exit', ok))));
const objs = Object.fromEntries(fs.readdirSync(out + '/o').map(f => [f, new Uint8Array(fs.readFileSync(out + '/o/' + f))]));
fs.writeFileSync(out + '/sim.a', (await runLLVM(['ar', 'crs', 'sim.a', ...Object.keys(objs)], objs))['sim.a']);
const head = o => Object.fromEntries(Object.entries(o).map(([k, v]) => [k, v instanceof Uint8Array ? (k.endsWith('.h') ? text.decode(v) : null) : head(v)]).filter(([, v]) => v && (typeof v === 'string' || Object.keys(v).length)));
const headers = head(files); delete headers.compat; fs.writeFileSync(out + '/headers.json', JSON.stringify(headers));
const flags = { cxx: [...cxx, ...common, ...own], link: esp ? ['2PWMffPv', '4PWMffffPv', '3PWMfffPv', '6PWMfffP10PhaseStatePv'].map(x => '-Wl,--wrap=_Z19_writeDutyCycle' + x) : [] };
fs.writeFileSync(out + '/flags.json', JSON.stringify(flags));
if (codes.some(x => x)) { console.log('some files failed'); process.exit(1); }
fs.writeFileSync(out + '/all.pch', await makePch({ runClang }, { headers, flags }));
for (const f of ['sim.a', 'headers.json', 'all.pch']) console.log(f, fs.statSync(out + '/' + f).size);
