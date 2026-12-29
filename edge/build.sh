#!/bin/sh
# Run at the repository root. Choose upstream LLVM via CROSS_CC if needed.
set -eu
mkdir -p target/edge
cc -O2 -Wall -Wextra -Werror -std=c99 edge/solve.c -o target/edge/solve
CCROSS=${CROSS_CC:-clang}
if command -v ld.lld >/dev/null 2>&1; then
  link_elf() { ld.lld "$@"; }
else
  host=$(rustc -vV | sed -n 's/^host: //p')
  lld="$(rustc --print sysroot)/lib/rustlib/$host/bin/rust-lld"
  link_elf() { "$lld" -flavor gnu "$@"; }
fi
build_edge_target() {
  name=$1
  shift
  "$CCROSS" "$@" -std=c99 -Oz -ffreestanding -fno-stack-protector -nostdlib -c edge/freestanding.c -o "target/edge/$name.o"
  link_elf --entry=plan64 --no-relax -Ttext=0x10000 "target/edge/$name.o" -o "target/edge/$name.elf"
}
build_edge_target m4 --target=armv7em-none-eabi -mcpu=cortex-m4 -mthumb -mfloat-abi=soft
build_edge_target rv32 --target=riscv32-unknown-elf -march=rv32im -mabi=ilp32 -mno-relax
"$CCROSS" --target=wasm32-unknown-unknown -std=c99 -Oz -ffreestanding -nostdlib -c edge/freestanding.c -o target/edge/web.o
if command -v wasm-ld >/dev/null 2>&1; then
  link_wasm() { wasm-ld "$@"; }
else
  host=$(rustc -vV | sed -n 's/^host: //p')
  wasm_lld="$(rustc --print sysroot)/lib/rustlib/$host/bin/rust-lld"
  link_wasm() { "$wasm_lld" -flavor wasm "$@"; }
fi
link_wasm --no-entry --export=plan64 --export=__heap_base --export-memory --strip-all target/edge/web.o -o target/edge/dispatch.wasm
