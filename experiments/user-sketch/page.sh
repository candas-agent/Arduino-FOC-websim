#!/bin/sh
# page.sh <out> <pack>...: the page as static files, from packs of build.mjs (folders named <board>-<version>). The big files are
# compressed here and unpacked by the page, and written as base64 text: some hosts do not serve binary files. The page keeps them (Cache storage).
set -e; cd "$(dirname "$0")"; O=$1; shift; G=node_modules/@yowasp/clang/gen; rm -rf "$O"; mkdir -p "$O/cc" "$O/shim"
cp web/index.html web/*.mjs "$O/"; cp -r web/vendor "$O/"; for f in sk/*.ino; do mkdir -p "$O/sk"; cp $f "$O/sk/$(basename $f .ino).txt"; done
cp node_modules/@bjorn3/browser_wasi_shim/dist/*.js "$O/shim/"; sed "s#'@bjorn3/browser_wasi_shim'#'./shim/index.js'#" web/engine.mjs > "$O/engine.mjs"
T=$(mktemp -d); Z() { gzip -9nc "$1" | base64 -w0 > "$2"; }
for k in core core2 core3 core4; do Z $G/llvm.$k.wasm "$O/cc/$k.txt" & done
# only the C and C++ files that WebAssembly programs use
mkdir $T/r; tar xf $G/llvm-resources.tar -C $T/r; (cd $T/r; rm -rf include/c++/v1/__cxx03 include/sanitizer share lib/wasm32-wasip1/libc.so; find . -mindepth 1 | sed 's#^\./##' | sort > $T/all
grep -vE '^include/[^/]*intrin[^/]*\.h$|^include/(opencl|altivec|vecintrin|hexagon|hvx)[^/]*$' $T/all > $T/l; tar cf $T/tar --format=ustar --mtime=@0 --owner=0 --group=0 --no-recursion -T $T/l); Z $T/tar "$O/cc/res.txt" &
for B in "$@"; do D="$O/boards/$(basename $B)"; mkdir -p "$D"; for p in sim.a:sim headers.json:headers all.pch:pch flags.json:flags; do Z $B/${p%:*} "$D/${p#*:}.txt" & done; done; wait
sed -i -E 's#\.bin\b#.txt#g' "$O/worker.mjs"
python3 - $G/bundle.js "$O" <<'P'
import sys, re, json, hashlib, glob, os
s, out = open(sys.argv[1]).read(), sys.argv[2]
s, n = re.subn(r'fetch3\(new URL\("\./llvm\.(core\d?)\.wasm", import\.meta\.url\)\)', r'fetchGz(new URL("./\1.txt", import.meta.url))', s)
s, m = re.subn(r'fetch3\(new URL\("\./llvm-resources\.tar", import\.meta\.url\)\)', 'fetchGz(new URL("./res.txt", import.meta.url))', s)
s, k = re.subn(r'tarEntry\.name\.split\("/"\)', 'tarEntry.name.replace(/\\\\/$/, "").split("/")', s)
assert (n, m, k) == (4, 1, 1), (n, m, k)
files = {os.path.relpath(f, out): [hashlib.sha256(open(f, 'rb').read()).hexdigest()[:12], os.path.getsize(f)] for f in sorted(glob.glob(out + '/cc/*.txt') + glob.glob(out + '/boards/*/*.txt'))}
json.dump(files, open(out + '/files.json', 'w'), indent=0)
open(out + '/cc/bundle.js', 'w').write('import "../keep.mjs";\n' + s)
P
rm -rf "$T"; du -sh "$O"; ls -l "$O"/cc/*.txt "$O"/boards/*/*.txt | awk '{print $5, $9}'
