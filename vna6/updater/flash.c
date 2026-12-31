/* Writes the main firmware. GPL-3.0-or-later.
 *
 * Only 0x08020000 to 0x080FFFFF, sectors 1 to 7 of bank 1. The updater's own
 * sector 0, the calibration in bank 2 and the option bytes are never written.
 * The 32 bytes with the header go in last: without them nothing is started, so
 * a pulled plug leaves the updater waiting for another try.
 * Registers: RM0433 and ST's stm32h743xx.h. */
#include "flash.h"
#define R32(a) (*(volatile uint32_t *)(uintptr_t)(a))
#define KEYR1 R32(0x52002004u)
#define CR1   R32(0x5200200Cu)
#define SR1   R32(0x52002010u)
#define CCR1  R32(0x52002014u)
#define ERRS  0x07EE0000u
#define PSIZE (3u << 4)
static void sync(void) { __asm__ volatile ("dsb sy\n isb sy" ::: "memory"); }
/* A half-written word can answer with a bus error. Ignore it while reading; the
 * check value shows that something is wrong. */
static void quiet(int on) {
    if (on) { __asm__ volatile ("cpsid f" ::: "memory"); R32(0xE000ED14u) |= 1u << 8; sync(); return; }
    sync();
    CCR1 = 3u << 25;
    R32(0xE000ED28u) = 0xFF00u;
    R32(0xE000ED14u) &= ~(1u << 8);
    sync();
    __asm__ volatile ("cpsie f" ::: "memory");
}
static const uint8_t *installed(uint32_t o) { return (const uint8_t *)(uintptr_t)(APP_BASE + o); }
int flash_check(Head *h) {
    quiet(1);
    const int r = image_check(installed, APP_MAX, h);
    quiet(0);
    return r;
}
static int idle(void) {
    for (unsigned n = 0; n < 40000000u; n++) if (!(SR1 & 7u)) return !(SR1 & ERRS);
    return 0;
}
static int row(uint32_t to, const uint8_t *p) {         /* 32 bytes */
    if (to < APP_BASE || to >= APP_BASE + APP_MAX) return 0;
    sync();
    for (unsigned i = 0; i < 32u; i += 4u)
        R32(to + i) = p[i] | (uint32_t)p[i + 1] << 8 | (uint32_t)p[i + 2] << 16 | (uint32_t)p[i + 3] << 24;
    sync();
    return idle();
}
int flash_write(Block at, uint32_t length, void (*progress)(unsigned)) {
    if (!length || length > APP_MAX || !idle()) return 1;
    if (CR1 & 1u) { KEYR1 = 0x45670123u; KEYR1 = 0xCDEF89ABu; sync(); }
    if (CR1 & 1u) return 2;
    int bad = 0;
    CCR1 = 0x07EF0000u;
    const unsigned n = (length + 0x1FFFFu) / 0x20000u;
    for (unsigned s = 1; s <= n && !bad; s++) {
        progress(40u * (s - 1u) / n);
        CR1 = PSIZE | 4u | s << 8; sync();
        CR1 = PSIZE | 4u | s << 8 | 1u << 7; sync();
        if (!idle()) bad = 3;
    }
    if (!bad) {
        CCR1 = 0x07EF0000u;
        CR1 = PSIZE | 2u; sync();
        for (uint32_t o = 0; o < length && !bad; o += 32u) {
            if (!(o & 0x1FFFu)) progress(40u + 55u * (o >> 5) / (length >> 5));
            if (o == HEAD_AT) continue;
            const uint8_t *p = at(o & ~511u);
            if (!p || !row(APP_BASE + o, p + (o & 511u))) bad = 4;
        }
        if (!bad && !row(APP_BASE + HEAD_AT, at(HEAD_AT & ~511u) + (HEAD_AT & 511u))) bad = 5;
    }
    CR1 = PSIZE; CR1 = PSIZE | 1u; sync();
    if (!bad) { Head h; if (flash_check(&h) != IMG_OK) bad = 6; }
    if (!bad) progress(100);
    return bad;
}
