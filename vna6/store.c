/* Settings and calibrations in the STM32's own flash. GPL-3.0-or-later.
 *
 * Bank 2 only (0x08100000 up). The firmware lives in bank 1 and link.ld keeps it
 * there. The option bytes and read protection are never touched: OPTKEYR and
 * OPTCR do not appear in this file.
 *
 * Two areas of three 128 KB sectors, 0x08100000 and 0x08160000. One is in use:
 * new records are added at its end, and the last one with a given number counts.
 * When it is full, the other area is erased, the current records are copied
 * there, and its first block is written last. So a cut-off save or change-over
 * loses at most the newest record. An area that holds anything else is left alone.
 * The sector at 0x081E0000 has the calibration of v0.3.51 to v0.3.56. It is only
 * read, so going back to one of those still finds it.
 * Registers: RM0433 and ST's stm32h743xx.h.
 */
#include "store.h"
#ifdef HOST
extern uint32_t host_flash[0x40000];
unsigned host_sr(void); void host_cmd(uint32_t cr); int host_unlock(void);
#define MEM(i) host_flash[i]              /* word i of bank 2 */
static int size_ok(void) { return 1; }
static void quiet(int on) { (void)on; }
static unsigned status(void) { return host_sr(); }
static void clear(void) {}
static void control(uint32_t v) { host_cmd(v); }
static int unlock(void) { return host_unlock(); }
#define barrier() (void)0
#else
#define R32(a) (*(volatile uint32_t *)(uintptr_t)(a))
#define MEM(i) R32(0x08100000u + 4u * (i))   /* word i of bank 2 */
#define KEYR2 R32(0x52002104u)
#define CR2   R32(0x5200210Cu)
#define SR2   R32(0x52002110u)
#define CCR2  R32(0x52002114u)
#define barrier() __asm__ volatile ("dsb sy\n isb sy" ::: "memory")
static int size_ok(void) { return (R32(0x1FF1E880u) & 0xFFFFu) == 2048u; }
/* A word whose writing was cut off can answer with a bus error. Ignore that
 * while reading; the check value catches bad data. */
static void quiet(int on) {
    if (on) {
        __asm__ volatile ("cpsid f" ::: "memory");
        R32(0xE000ED14u) |= 1u << 8;
        barrier();
    } else {
        barrier();
        CCR2 = 3u << 25;
        R32(0xE000ED28u) = 0xFF00u;
        R32(0xE000ED14u) &= ~(1u << 8);
        barrier();
        __asm__ volatile ("cpsie f" ::: "memory");
    }
}
static unsigned status(void) { return SR2; }
static void clear(void) { CCR2 = 0x07EF0000u; }
static void control(uint32_t v) { CR2 = v; barrier(); }
static int unlock(void) {
    if (CR2 & 1u) { KEYR2 = 0x45670123u; KEYR2 = 0xCDEF89ABu; barrier(); }
    return !(CR2 & 1u);
}
#endif
#define LOCK  1u
#define PG    2u
#define SER   4u
#define PSIZE (3u << 4)                 /* only affects speed at 3.3 V */
#define START (1u << 7)
#define BUSY  7u                        /* BSY, WBNE, QW */
#define ERRS  0x07EE0000u
#define AREA  0x18000u                  /* words: three sectors */
#define AMAGIC 0x4A56364Cu
#define RMAGIC 0x4A565236u
#define OLD   0x38000u                  /* 0x081E0000 */
#define OLDMAGIC 0x4A56434Cu
extern uint32_t systick_now(void);
extern void tick(void);

static uint32_t mix(uint32_t h, uint32_t v) { h ^= v; return (h << 5 | h >> 27) * 0x9E3779B1u; }
static uint32_t check(const uint32_t *p, unsigned n, uint32_t h) { for (unsigned i = 0; i < n; i++) h = mix(h, p[i]); return h; }
static uint32_t check_mem(unsigned at, unsigned n, uint32_t h) { for (unsigned i = 0; i < n; i++) h = mix(h, MEM(at + i)); return h; }

static int ready;                       /* 1 = index[] is right, -1 = no usable area */
static unsigned base, gen, end, index[STORE_IDS];      /* index: word of the newest record, 0 = none */

static int wait(uint32_t ms) {          /* 0 = done without error */
    const uint32_t t = systick_now();
    while (status() & BUSY) { tick(); if (systick_now() - t > ms) return 1; }
    return (status() & ERRS) != 0;
}
static int put8(unsigned to, const uint32_t *p) {      /* one 256-bit flash word */
    if (to < 8u && !p) return 1;
    control(PSIZE | PG);
    barrier();
    for (unsigned i = 0; i < 8u; i++) MEM(to + i) = p[i];
    barrier();
    if (wait(50)) return 1;
    for (unsigned i = 0; i < 8u; i++) if (MEM(to + i) != p[i]) return 1;
    return 0;
}
static void lock(void) { control(PSIZE); control(PSIZE | LOCK); }
static int begin(void) { if (!size_ok() || (status() & BUSY) || !unlock()) return 1; clear(); return 0; }
/* 0 blank, 1 ours, 2 something else */
static int whose(unsigned a) {
    uint32_t h[16], used = 0;
    for (unsigned i = 0; i < 16u; i++) h[i] = MEM(a + i);
    if (h[0] == AMAGIC && h[1] == ~h[2]) return 1;
    for (unsigned i = 0; i < AREA; i++) used |= ~MEM(a + i);
    if (!used) return 0;
    for (unsigned i = 0; i < 8u; i++) if (h[i] != 0xFFFFFFFFu) return h[0] == AMAGIC ? 1 : 2;
    return h[8] == RMAGIC ? 1 : 2;      /* a change-over that was cut off */
}
static uint32_t gen_of(unsigned a) { return MEM(a) == AMAGIC && MEM(a + 1u) == ~MEM(a + 2u) ? MEM(a + 1u) : 0u; }
static unsigned size(unsigned len) { return 8u + ((len + 31u) / 32u) * 8u; }
static void scan(void) {
    unsigned at = 8;
    for (unsigned i = 0; i < STORE_IDS; i++) index[i] = 0;
    end = 0;
    while (at + 8u <= AREA) {
        uint32_t h[8], any = 0;
        for (unsigned i = 0; i < 8u; i++) { h[i] = MEM(base + at + i); any |= ~h[i]; }
        if (!any) {                     /* blank. Is the rest blank too? */
            if (!end) end = at;
            at += 8u;
            continue;
        }
        end = 0;
        if (h[0] == RMAGIC && h[1] < STORE_IDS && h[2] <= STORE_LEN && h[5] == check(h, 5, 7) && at + size(h[2]) <= AREA) {
            if (check_mem(base + at + 8u, (h[2] + 3u) / 4u, h[3]) == h[4]) index[h[1]] = at;
            at += size(h[2]);
        } else at += 8u;                /* a cut-off write */
    }
    if (!end) end = AREA;
}
static void setup(void) {
    if (ready) return;
    ready = -1;
    if (!size_ok()) return;
    quiet(1);
    const uint32_t a = gen_of(0), b = gen_of(AREA);
    base = b > a ? AREA : 0u; gen = b > a ? b : a;
    if (gen) scan(); else { end = 0; for (unsigned i = 0; i < STORE_IDS; i++) index[i] = 0; }
    quiet(0);
    ready = 1;
}
/* Take the area at `to` into use, with the current records. */
static int change(unsigned to) {
    quiet(1);
    const int w = whose(to);
    uint32_t used = 0;
    for (unsigned i = 0; i < AREA; i++) used |= ~MEM(to + i);
    quiet(0);
    if (w == 2) return 4;
    if (used) for (unsigned k = 0; k < 3u; k++) {
        const uint32_t cr = PSIZE | SER | ((to / 0x8000u + k) << 8);
        control(cr); control(cr | START);
        if (wait(8000)) return 5;
    }
    if (used) { used = 0; for (unsigned i = 0; i < AREA; i++) used |= ~MEM(to + i); if (used) return 5; }
    clear();
    unsigned at = 8, now[STORE_IDS];
    for (unsigned i = 0; i < STORE_IDS; i++) {
        now[i] = 0;
        if (!gen || !index[i]) continue;
        const unsigned n = size(MEM(base + index[i] + 2u));
        if (n == 8u) continue;          /* a deleted record */
        for (unsigned k = 0; k < n; k += 8u) {
            uint32_t q[8];
            for (unsigned j = 0; j < 8u; j++) q[j] = MEM(base + index[i] + k + j);
            if (put8(to + at + k, q)) return 6;
        }
        now[i] = at; at += n;
    }
    const uint32_t h[8] = {AMAGIC, gen + 1u, ~(gen + 1u), 0, 0, 0, 0, 0};
    if (put8(to, h)) return 6;
    base = to; gen++; end = at;
    for (unsigned i = 0; i < STORE_IDS; i++) index[i] = now[i];
    return 0;
}
int store_write(unsigned id, const void *from, unsigned len) {
    const uint32_t *p = from;
    int e = 0;
    setup();
    if (ready < 0 || id >= STORE_IDS || len > STORE_LEN || (len & 3u)) return 1;
    if (begin()) return 2;
    if (!gen) e = change(0);
    if (!e && end + size(len) > AREA) e = change(base ? 0u : AREA);
    if (!e && end + size(len) > AREA) e = 3;
    if (!e) {
        uint32_t h[8] = {RMAGIC, id, len, end, 0, 0, 0, 0};
        const unsigned at = end;
        h[4] = check(p, len / 4u, h[3]); h[5] = check(h, 5, 7);
        end += size(len);
        e = put8(base + at, h) ? 6 : 0;
        for (unsigned k = 0; !e && k < len / 4u; k += 8u) {
            uint32_t q[8];
            for (unsigned j = 0; j < 8u; j++) q[j] = k + j < len / 4u ? p[k + j] : 0u;
            e = put8(base + at + 8u + k, q) ? 6 : 0;
        }
        if (!e) index[id] = at;
    }
    lock();
    return e;
}
int store_read(unsigned id, void *to, unsigned len) {
    uint32_t *p = to;
    setup();
    if (ready < 0 || id >= STORE_IDS || !gen || !index[id] || (len & 3u)) return 0;
    if (MEM(base + index[id] + 2u) != len) return 0;
    for (unsigned i = 0; i < len / 4u; i++) p[i] = MEM(base + index[id] + 8u + i);
    return 1;
}
int store_has(unsigned id) { setup(); return ready > 0 && id < STORE_IDS && gen && index[id] && MEM(base + index[id] + 2u); }
int store_old(uint32_t *to, unsigned n, uint32_t *a, uint32_t *b) {
    uint32_t h[8];
    if (!size_ok()) return 0;
    quiet(1);
    for (unsigned i = 0; i < 8u; i++) h[i] = MEM(OLD + i);
    const int ours = h[0] == OLDMAGIC && h[1] == n;
    if (ours) for (unsigned i = 0; i < n; i++) to[i] = MEM(OLD + 8u + i);
    quiet(0);
    if (!ours || check(to, n, mix(mix(mix(OLDMAGIC, n), h[2]), h[3])) != h[4]) return 0;
    *a = h[2]; *b = h[3];
    return 1;
}
