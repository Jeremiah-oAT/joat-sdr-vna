/* What the updater and the main firmware agree on. GPL-3.0-or-later.
 *
 * 0x08000000  128 KB  updater, never written by itself
 * 0x08020000  896 KB  main firmware
 * 0x081E0000  128 KB  calibration (store.c), not touched by updates
 * A release .bin holds the updater, padded to 128 KB, then the main firmware,
 * so the same file works in CubeProgrammer and on the USB drive.
 */
#pragma once
#include <stdint.h>
#define APP_BASE  0x08020000u
#define APP_MAX   0x000E0000u
#define APP_SKIP  0x20000u              /* where the main firmware starts in the file */
#define HEAD_AT   0x3E0u                /* 32 bytes inside the vector table */
#define HEAD_MAGIC 0x4136564Au
typedef struct { uint32_t magic, format, version, base, length, crc, spare, inverse; } Head;
#define KEY_ROM   0x4A4F4154u           /* left at 0x2001FFF0 before a reset, with its inverse */
#define KEY_DRIVE 0x4A4F5550u
static inline __attribute__((noreturn, unused)) void image_restart(uint32_t key) {
    volatile uint32_t *const k = (volatile uint32_t *)0x2001FFF0u;
    __asm__ volatile ("cpsid i" ::: "memory");
    k[0] = key; k[1] = ~key;
    __asm__ volatile ("dsb sy" ::: "memory");
    *(volatile uint32_t *)0xE000ED0Cu = 0x05FA0004u;
    __asm__ volatile ("dsb sy" ::: "memory");
    for (;;) (void)0;
}
