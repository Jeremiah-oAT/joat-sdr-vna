#!/bin/sh
# Build on macOS/Linux with LLVM clang + ld.lld. Python extracts flash bytes.
set -eu
cd "$(dirname "$0")"
CC=${CC:-clang}
LD=${LD:-ld.lld}
CF="--target=thumbv7em-none-eabi -mcpu=cortex-m7 -mthumb -mfloat-abi=soft -Oz -g -ffreestanding -fno-builtin -fno-unwind-tables -fno-asynchronous-unwind-tables -fdata-sections -ffunction-sections -Wall -Wextra -Werror"
for f in main protocol usb lcd fmc screen dfu synth rfsw adc vna store draw logo ui; do
    FP=; case $f in vna|ui) FP="-mfloat-abi=softfp -mfpu=fpv5-sp-d16 -fno-math-errno";; esac
    "$CC" $CF $FP -I. -Ifreestanding -c "$f.c" -o "$f.o"
done
"$CC" --target=thumbv7em-none-eabi -mcpu=cortex-m7 -mthumb -c startup.S -o startup.o
"$LD" -T link.ld --gc-sections -Map=firmware.map -o firmware.elf startup.o main.o protocol.o usb.o lcd.o fmc.o screen.o dfu.o synth.o rfsw.o adc.o vna.o store.o draw.o logo.o ui.o
# The updater: first 128 KB, shares the LCD and USB drivers.
for f in updater/main updater/disk updater/check updater/msc updater/desc updater/flash usb fmc; do
    "$CC" $CF -DUPDATER -I. -Iupdater -Ifreestanding -c "$f.c" -o "updater/$(basename $f)_u.o"
done
"$CC" --target=thumbv7em-none-eabi -mcpu=cortex-m7 -mthumb -c updater/start.S -o updater/start_u.o
"$LD" -T updater/link.ld --gc-sections -Map=updater/updater.map -o updater/updater.elf updater/*_u.o
python3 pack.py updater/updater.elf firmware.elf JoAT_VNA6_v0.4.1.bin 0.4.1
