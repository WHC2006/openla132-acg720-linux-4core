#!/bin/bash
# Build the 4-core bare-metal test image and packed SD/UART-flash image.
# Output: 4core_test.bin (loaded at 0x00200000) and 4core_test.img (header + payload).
set -e
cd "$(dirname "$0")"
TC="${TC_PREFIX:-${CROSS_COMPILE:-loongarch32s-unknown-linux-gnusf-}}"
if ! command -v "${TC}gcc" >/dev/null 2>&1; then
    for p in loongarch32s-unknown-linux-gnusf- \
             /home/whc/la32/loongarch32s-unknown-linux-gnusf-gcc-16.2.0-ubuntu22.04/bin/loongarch32s-unknown-linux-gnusf-; do
        if command -v "${p}gcc" >/dev/null 2>&1; then
            TC="$p"
            break
        fi
    done
fi
EXTRA_CFLAGS="${EXTRA_CFLAGS:--DCOHERENCE_TEST}"
"${TC}gcc" -march=la32v1.0 -mabi=ilp32s -O2 -G0 -fno-pic -fno-pie \
    -ffreestanding -fno-stack-protector -fno-asynchronous-unwind-tables \
    -fno-unwind-tables -nostdlib -T linker.ld $EXTRA_CFLAGS \
    entry.S 4core_test.c -o 4core_test.elf
"${TC}objcopy" -O binary 4core_test.elf 4core_test.flat
python3 pack.py 4core_test.flat 4core_test.bin 4core_test.img
