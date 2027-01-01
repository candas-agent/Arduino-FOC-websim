// a program and its settings in the link itself: deflate with a dictionary of what every SimpleFOC sketch says, then letters that a link accepts
import { deflateSync, inflateSync, strToU8, strFromU8 } from './vendor/fflate.js';
import { DICT } from './dict.mjs';
const dictionary = strToU8(DICT);
export function pack(o) {
  const a = deflateSync(strToU8(JSON.stringify([1, o.ino, o.board, o.lib, o.motor, o.fields || {}])), { level: 9, mem: 12, dictionary });
  let s = ''; for (const x of a) s += String.fromCharCode(x);
  return 'p1-' + btoa(s).replace(/\+/g, '-').replace(/\//g, '_').replace(/=+$/, '');
}
export function unpack(t) {
  const m = /p1-([\w-]+)/.exec(t || ''); if (!m) return null;
  try { const a = Uint8Array.from(atob(m[1].replace(/-/g, '+').replace(/_/g, '/')), x => x.charCodeAt(0));
    const [v, ino, board, lib, motor, fields] = JSON.parse(strFromU8(inflateSync(a, { dictionary })));
    return v === 1 && typeof ino === 'string' ? { ino, board, lib, motor, fields: fields && typeof fields === 'object' ? fields : {} } : null;
  } catch { return null; }
}
