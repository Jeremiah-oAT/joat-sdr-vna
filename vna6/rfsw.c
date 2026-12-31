/* RF switch control lines. GPL-3.0-or-later.
 *
 * Traced by JoAT with 1k to ground, 2026-12-27:
 *   U28 PC3   U35 PA1   U37 PA5   U38 PC4   U39 PA7
 * U36 is not traced (PC6 or PC8 expected) and is not driven here.
 * Which way a high or low level throws each switch is not known yet.
 * Lines stay inputs until an SW or RF command is sent.
 */
#include "rfsw.h"
#include "usb.h"
#define N 5u
static const struct { uint8_t name, port, pin; } sw[N] = {
    {28, 2, 3}, {35, 0, 1}, {37, 0, 5}, {38, 2, 4}, {39, 0, 7},
};
static uint8_t on[N], level[N];

#ifdef HOST
void hw_drive(unsigned port, unsigned pin, int v);   /* -1 = input */
unsigned hw_in(unsigned port, unsigned pin);
#else
#define R32(a) (*(volatile uint32_t *)(uintptr_t)(a))
static void hw_drive(unsigned port, unsigned pin, int v) {
    const uint32_t g = 0x58020000u + 0x400u * port, two = 3u << (2u * pin);
    R32(0x580244E0u) |= 1u << port;
    (void)R32(0x580244E0u);
    if (v < 0) { R32(g + 12u) &= ~two; R32(g) &= ~two; return; }
    R32(g + 24u) = 1u << (v ? pin : pin + 16u);      /* level before mode */
    R32(g + 4u) &= ~(1u << pin);                     /* push-pull */
    R32(g + 8u) &= ~two;                             /* slowest edges */
    R32(g + 12u) &= ~two;
    R32(g) = (R32(g) & ~two) | (1u << (2u * pin));
}
static unsigned hw_in(unsigned port, unsigned pin) {
    __asm__ volatile ("dsb sy" ::: "memory");
    for (volatile unsigned i = 0; i < 4000u; i++) (void)0;
    return (R32(0x58020000u + 0x400u * port + 16u) >> pin) & 1u;
}
#endif

/* PC6 and PC8 are the likely control lines of U36. Until that is known they are
 * never driven: the chip's own 40k pull is enough for a switch control input. */
#ifdef HOST
void hw_pull(unsigned pin, int v);
#else
static void hw_pull(unsigned pin, int v) {
    const uint32_t g = 0x58020800u, two = 3u << (2u * pin);
    R32(g) &= ~two;
    R32(g + 12u) = (R32(g + 12u) & ~two) | ((v < 0 ? 0u : v ? 1u : 2u) << (2u * pin));
}
#endif
void rfsw_pull(unsigned pc6, unsigned pc8) { hw_pull(6, (int)pc6); hw_pull(8, (int)pc8); }
void rfsw_unpull(void) { hw_pull(6, -1); hw_pull(8, -1); }

static void set(unsigned k, unsigned v) {
    level[k] = (uint8_t)v; on[k] = 1;
    hw_drive(sw[k].port, sw[k].pin, (int)v);
}
uint16_t rfsw_held(unsigned port) {
    uint16_t m = 0;
    for (unsigned k = 0; k < N; k++) if (on[k] && sw[k].port == port) m |= (uint16_t)(1u << sw[k].pin);
    return m;
}
void rfsw_default(void) { for (unsigned k = 0; k < N; k++) if (!on[k]) set(k, 0); }

static char *put(char *p, const char *s) { while (*s) *p++ = *s++; *p = 0; return p; }
static char *name(char *p, unsigned k) {
    *p++ = 'U'; *p++ = (char)('0' + sw[k].name / 10u); *p++ = (char)('0' + sw[k].name % 10u);
    *p = 0;
    return p;
}
static void list(void) {
    char b[160], *p = put(b, "SW ");
    for (unsigned k = 0; k < N; k++) {
        p = name(p, k);
        p = put(p, !on[k] ? "=off " : level[k] ? "=1 " : "=0 ");
        if (on[k] && hw_in(sw[k].port, sw[k].pin) != level[k]) p = put(p, "(PIN DISAGREES) ");
    }
    put(p, "\r\n");
    usb_send_text(b);
}
static int same(const char *a, const char *b) { while (*a && *a == *b) { a++; b++; } return *a == *b; }

/* Combination 1-32. Fast to slow: U35, U37, U38, then U28, then U39, so
 * 1-8 have U28 and U39 off, 9-16 U28 on, 17-24 U39 on, 25-32 both on. */
void rfsw_combo(unsigned n) {
    static const uint8_t order[N] = {1, 2, 3, 0, 4};
    for (unsigned i = 0; i < N; i++) set(order[i], ((n - 1u) >> i) & 1u);
}
static uint8_t kept[N];
void rfsw_save(void) { for (unsigned k = 0; k < N; k++) kept[k] = level[k]; }
void rfsw_restore(void) { for (unsigned k = 0; k < N; k++) set(k, kept[k]); }

int rfsw_command(const char *s) {
    if (s[0] == ':' && s[1] == 'C' && s[2] >= '0' && s[2] <= '9') {      /* SW:C25 */
        unsigned n = (unsigned)(s[2] - '0');
        if (s[3] >= '0' && s[3] <= '9' && !s[4]) n = n * 10u + (unsigned)(s[3] - '0');
        else if (s[3]) return 0;
        if (n < 1u || n > 32u) return 0;
        rfsw_combo(n);
        list();
        return 1;
    }
    if (same(s, "?")) { list(); return 1; }
    if (same(s, ":0") || same(s, ":1")) {
        for (unsigned k = 0; k < N; k++) set(k, s[1] == '1');
        list();
        return 1;
    }
    if (same(s, ":OFF")) {
        for (unsigned k = 0; k < N; k++) { on[k] = 0; hw_drive(sw[k].port, sw[k].pin, -1); }
        list();
        return 1;
    }
    if (same(s, ":TEST")) {              /* each line both ways, then as before */
        unsigned bad = 0;
        for (unsigned k = 0; k < N; k++) {
            unsigned was_on = on[k], was = level[k], lo, hi;
            set(k, 0); lo = hw_in(sw[k].port, sw[k].pin);
            set(k, 1); hi = hw_in(sw[k].port, sw[k].pin);
            char b[48], *p = name(b, k);
            p = put(p, lo == 0u && hi == 1u ? " control line OK" : " control line STUCK ");
            if (lo) { p = put(p, "high"); bad = 1; }
            if (!hi) { p = put(p, "low"); bad = 1; }
            put(p, "\r\n");
            usb_send_text(b);
            set(k, was_on ? was : 0u);
            if (!was_on || lo || !hi) { on[k] = 0; hw_drive(sw[k].port, sw[k].pin, -1); }
        }
        usb_send_text(bad ? "SW TEST: problem found, send this to Claude\r\n" : "SW TEST: all 5 lines OK\r\n");
        return 1;
    }
    for (unsigned k = 0; k < N; k++)
        if (s[0] == ':' && s[1] == '0' + sw[k].name / 10 && s[2] == '0' + sw[k].name % 10 && !s[3]) {
            set(k, on[k] ? !level[k] : 1u);
            list();
            return 1;
        }
    return 0;
}
