#!/bin/sh
# Builds update.bin for the NanoVNA-F V3 in this folder. Needs clang, ld.lld and llvm-objcopy (any recent LLVM).
# SPDX-License-Identifier: GPL-3.0-or-later
set -e
cd "$(dirname "$0")"
CC=${CC:-clang}; LD=${LD:-ld.lld}; OBJCOPY=${OBJCOPY:-llvm-objcopy}
CF="--target=thumbv7em-none-eabihf -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -O2 -ffreestanding -fno-math-errno -nostdlib -ffunction-sections -fdata-sections"
for f in board gfx ui logo lcd_panels lmx_init_tab startup main touch rf rx store usb; do $CC $CF -c $f.c -o $f.o; done
$LD -T link.ld --gc-sections -o fw.elf *.o
$OBJCOPY -O binary fw.elf update.bin
echo "built update.bin"
