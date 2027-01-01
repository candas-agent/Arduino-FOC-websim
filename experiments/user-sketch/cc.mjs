import { runClang } from '@yowasp/clang';
import fs from 'fs'; import path from 'path';
export function tree(dir, filter = () => true) {
  const o = {};
  for (const e of fs.readdirSync(dir, {withFileTypes: true})) {
    const p = path.join(dir, e.name);
    if (e.isDirectory()) o[e.name] = tree(p, filter); else if (filter(p)) o[e.name] = new Uint8Array(fs.readFileSync(p));
  }
  return o;
}
export async function run(args, files) {
  let err = ''; const t = performance.now();
  try { const out = await runClang(args, files, { stderr: b => { if (b) err += new TextDecoder().decode(b); }, stdout: b => { if (b) err += new TextDecoder().decode(b); } });
    return { out, err, ms: performance.now() - t }; }
  catch (e) { return { out: e.files, fail: String(e), err, ms: performance.now() - t }; }
}
