#!/bin/sh
# page.sh <board pack from build.mjs> <out>: the trial page as static files. The big files are compressed here and unpacked by the page,
# so their size does not depend on the web server.
set -e; cd "$(dirname "$0")"; B=$1; O=$2; G=node_modules/@yowasp/clang/gen; rm -rf "$O"; mkdir -p "$O/cc" "$O/board" "$O/sk" "$O/shim"
cp web/index.html web/worker.mjs "$O/"; for f in web/sk/*.ino; do cp $f "$O/sk/$(basename $f .ino).txt"; done
cp node_modules/@bjorn3/browser_wasi_shim/dist/*.js "$O/shim/"; sed "s#'@bjorn3/browser_wasi_shim'#'./shim/index.js'#" web/engine.mjs > "$O/engine.mjs"
for k in core core2 core3 core4; do gzip -9c $G/llvm.$k.wasm > "$O/cc/$k.bin"; done
# only the C and C++ files that WebAssembly programs use
T=$(mktemp -d); tar xf $G/llvm-resources.tar -C $T; (cd $T; rm -rf include/c++/v1/__cxx03 include/sanitizer share lib/wasm32-wasip1/libc.so; find . -mindepth 1 | sed 's#^\./##' | sort > $T.txt
grep -vE '^include/[^/]*intrin[^/]*\.h$|^include/(opencl|altivec|vecintrin|hexagon|hvx)[^/]*$' $T.txt > $T.l; tar cf $T.tar --format=ustar --no-recursion -T $T.l); gzip -9c $T.tar > "$O/cc/res.bin"
cp $B/flags.json "$O/board/"; for p in sim.a:sim headers.json:headers all.pch:pch; do gzip -9c $B/${p%:*} > "$O/board/${p#*:}.bin"; done
python3 - $G/bundle.js "$O/cc/bundle.js" <<'P'
import sys, re
s = open(sys.argv[1]).read()
s, n = re.subn(r'fetch3\(new URL\("\./llvm\.(core\d?)\.wasm", import\.meta\.url\)\)', r'fetchGz(new URL("./\1.bin", import.meta.url))', s)
s, m = re.subn(r'fetch3\(new URL\("\./llvm-resources\.tar", import\.meta\.url\)\)', 'fetchGz(new URL("./res.bin", import.meta.url))', s)
s, k = re.subn(r'tarEntry\.name\.split\("/"\)', 'tarEntry.name.replace(/\\\\/$/, "").split("/")', s)
assert (n, m, k) == (4, 1, 1), (n, m, k)
head = '''let got = 0;
globalThis.fetchGz = async u => { const r = await fetch(u); if (!r.ok) throw new Error(u + ' ' + r.status);
  const count = new TransformStream({ transform(c, x) { got += c.length; globalThis.onBytes?.(got); x.enqueue(c); } });
  return new Response(r.body.pipeThrough(count).pipeThrough(new DecompressionStream('gzip')), { headers: { 'content-type': 'application/wasm' } }); };
'''
open(sys.argv[2], 'w').write(head + s)
P
du -sh "$O"; ls -l "$O"/*/*.bin
