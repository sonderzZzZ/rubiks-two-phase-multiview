#!/bin/sh
# Rebuilds solver.wasm from solver.c with Zig's C compiler (pip install ziglang==0.13.0):
#   ./build.sh            (or ZIGCC="zig cc" ./build.sh)
set -e
EXP=""
for s in init solve IN_STATE IN_MAP IN_SIB OUT_MOVES OUT_LEN OUT_VIEW OUT_NODES OUT_PROVEN OUT_D1; do EXP="$EXP -Wl,--export=$s"; done
${ZIGCC:-python3 -m ziglang cc} -target wasm32-freestanding -O3 -mbulk-memory -nostdlib -Wl,--no-entry -Wl,-z,stack-size=1048576 $EXP -o solver.wasm solver.c
