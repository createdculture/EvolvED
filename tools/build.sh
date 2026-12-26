#!/usr/bin/env bash
# tools/build.sh [test]   Builds EvolvED for armv7 and aarch64 into dist/EvolvED-<version>.zip.
# KIT = a checkout of open-mpc/mpc-vst-plugins (default ../mpc-vst-plugins). SDK (optional) = Akai's SDK, to validate the result.
set -euo pipefail
cd "$(dirname "$0")/.."
VERSION=0.2.0
F="-Isrc -Ianalog -Ikit/wrapper -D_FILE_OFFSET_BITS=64"
if [ "${1:-}" = test ]; then
    mkdir -p vst/build
    for t in test_engine test_stress; do
        S="$(ls src/*.c)"; if grep -q 'engine.c"' test/$t.c; then S="$(ls src/*.c | grep -v engine.c)"; fi
        ${CC:-cc} -O1 -g -fsanitize=address,undefined $F -o vst/build/$t test/$t.c $S -lm
        vst/build/$t
    done
    exit
fi
KIT="$(cd "${KIT:-../mpc-vst-plugins}" && pwd)"
bash tools/make_layout.sh
python3 "$KIT/tools/gen_vst.py" vst/vst.json
OUT="$PWD/vst/build/skin/Granular Drift - VST - EvolvED"
rm -rf "$OUT/Presets"
mkdir -p "$OUT/SYSEX" dist
build() {   # target, output, extra flags
    python3 -m ziglang cc -target "$1" ${3:-} src/engine.c src/curves.c src/syx.c src/waves.c src/presets.c kit/wrapper/vst2_wrap.c \
        $F -Ivst/build -O3 -DPE_DEFAULT_OS=2 -fPIC -shared -fvisibility=hidden -std=gnu11 -o "$2" -lm -lpthread -ldl -s
}
build arm-linux-gnueabihf.2.31 "$OUT/evolved-arm32.so" -mcpu=cortex_a17
build aarch64-linux-gnu.2.31 "$OUT/evolved-arm64.so"
cat > "$OUT/plugin.json" <<J
{
  "name": "EvolvED", "manufacturer": "Granular Drift", "uid": "GdEv", "format": "vst2", "kind": "instrument",
  "file32": "evolved-arm32.so", "file64": "evolved-arm64.so",
  "numInputs": 0, "numOutputs": 2, "version": "$VERSION", "category": "Synth",
  "description": "Four-voice analog/digital hybrid synthesizer. Fork of Morpho-PE by sd88me.",
  "author": "Granular Drift; based on Morpho-PE by sd88me", "license": "GPL-3.0-or-later"
}
J
cat > "$OUT/version.xml" <<X
<?xml version='1.0' encoding='utf-8'?>
<plugincontent version="1.0">
	<identifier>Granular Drift.vst.evolved</identifier>
	<version>$VERSION.0</version>
	<uiversion>0.1.0.0</uiversion>
</plugincontent>
X
cp README.md CREDITS.md CHANGELOG.md LICENSE LICENSE-MIT "$OUT/"
cp kit/LICENSE "$OUT/LICENSE-kit"
if [ -n "${SDK:-}" ]; then python3 "$SDK/tools/validate.py" "$OUT" | tail -1; fi
rm -f "dist/EvolvED-$VERSION.zip"
(cd "$OUT/.." && zip -qr "$OLDPWD/dist/EvolvED-$VERSION.zip" "Granular Drift - VST - EvolvED")
echo "dist/EvolvED-$VERSION.zip"
