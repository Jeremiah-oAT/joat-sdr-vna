/* Calibration in the STM32's own flash. GPL-3.0-or-later.
 *
 * One sector only: bank 2, sector 7, 0x081E0000 to 0x081FFFFF, the last 128 KB
 * of the chip. The firmware lives in bank 1 and link.ld keeps it there.
 * JoAT approved this area on 2026-12-28. The option bytes and read protection
 * are never touched: OPTKEYR and OPTCR do not appear in this file.
 * Layout: a 32-byte header, then the data. The header is written last, so an
 * interrupted save is simply not found. A sector that holds anything else is
 * left alone. Registers: RM0433 and ST's stm32h743xx.h.
 */
#include "store.h"
#define BASE 0x081E0000u
#define MAGIC 0x4A56434Cu               /* change it when the layout changes */
#ifdef HOST
extern uint32_t host_flash[0x8000];
unsigned host_sr(void); void host_cmd(uint32_t cr); int host_unlock(void);
#define MEM(i) host_flash[i]
static int size_ok(void) { return 1; }
static void quiet(int on) { (void)on; }
static unsigned status(void) { return host_sr(); }
static void clear(void) {}
static void control(uint32_t v) { host_cmd(v); }
static int unlock(void) { return host_unlock(); }
#define barrier() (void)0
#else
#define R32(a) (*(volatile uint32_t *)(uintptr_t)(a))
#define MEM(i) R32(BASE + 4u * (i))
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
#define SEC7  (7u << 8)
#define BUSY  7u                        /* BSY, WBNE, QW */
#define ERRS  0x07EE0000u

enum { IDLE, ERASE, WRITE, HEAD, CHECK };
static unsigned state, at, words;
static const uint32_t *src;
static uint32_t head[8];
extern uint32_t systick_now(void);
static uint32_t since;

static uint32_t mix(uint32_t h, uint32_t v) { h ^= v; return (h << 5 | h >> 27) * 0x9E3779B1u; }
static uint32_t check(const uint32_t *p, unsigned n, uint32_t a, uint32_t b) {
    uint32_t h = mix(mix(mix(MAGIC, n), a), b);
    for (unsigned i = 0; i < n; i++) h = mix(h, p[i]);
    return h;
}
int store_load(uint32_t *to, unsigned n, uint32_t *a, uint32_t *b) {
    uint32_t h[8];
    if (!size_ok() || state != IDLE || n > STORE_MAX) return 0;
    quiet(1);
    for (unsigned i = 0; i < 8u; i++) h[i] = MEM(i);
    const int ours = h[0] == MAGIC && h[1] == n;
    if (ours) for (unsigned i = 0; i < n; i++) to[i] = MEM(8u + i);
    quiet(0);
    if (!ours || check(to, n, h[2], h[3]) != h[4]) return 0;
    *a = h[2]; *b = h[3];
    return 1;
}
int store_busy(void) { return state != IDLE; }
int store_save(const uint32_t *from, unsigned n, uint32_t a, uint32_t b) {
    unsigned other = 0;
    if (!size_ok() || state != IDLE || !n || n > STORE_MAX || (n & 7u)) return 0;
    quiet(1);
    const uint32_t first = MEM(0);
    for (unsigned i = 8u + STORE_MAX; i < 0x8000u; i++) other |= ~MEM(i);
    quiet(0);
    if (other || (first != MAGIC && first != 0xFFFFFFFFu)) return 0;     /* not ours */
    if (status() & BUSY) return 0;
    if (!unlock()) return 0;
    clear();
    src = from; words = n; at = 0;
    for (unsigned i = 0; i < 8u; i++) head[i] = 0;
    head[0] = MAGIC; head[1] = n; head[2] = a; head[3] = b; head[4] = check(from, n, a, b);
    control(PSIZE | SER | SEC7);
    control(PSIZE | SER | SEC7 | START);
    since = systick_now();
    state = ERASE;
    return 1;
}
static void put8(unsigned to, const uint32_t *p) {      /* one 256-bit flash word */
    barrier();
    for (unsigned i = 0; i < 8u; i++) MEM(to + i) = p[i];
    barrier();
}
static int over(int ok) {
    control(PSIZE);
    control(PSIZE | LOCK);
    state = IDLE;
    return ok ? 2 : 3;
}
int store_poll(void) {
    if (state == IDLE) return 0;
    const unsigned s = status();
    if (s & ERRS) return over(0);
    if (s & BUSY) return systick_now() - since > 8000u ? over(0) : 1;
    if (state == ERASE) {
        uint32_t used = 0;
        for (unsigned i = 0; i < 8u + words; i++) used |= ~MEM(i);
        if (used) return over(0);
        clear();
        control(PSIZE | PG);
        state = WRITE;
        return 1;
    }
    if (state == WRITE) {
        put8(8u + at, src + at);
        at += 8u;
        if (at >= words) state = HEAD;
        return 1;
    }
    if (state == HEAD) { put8(0, head); state = CHECK; return 1; }
    int same = 1;
    for (unsigned i = 0; i < 8u; i++) same &= MEM(i) == head[i];
    for (unsigned i = 0; i < words; i++) same &= MEM(8u + i) == src[i];
    return over(same);
}
