/* Analog input reader for the receiver search. GPL-3.0-or-later.
 * ADC1, 16 bit, one pin at a time, 100000 samples a second paced by the cycle
 * counter. Every pin is a high-impedance input; nothing is driven.
 * Register use: RM0433, ADC chapter. */
#include <stdint.h>
#include "adc.h"
#include "usb.h"
#include "synth.h"
#define N 500u
#define R32(a) (*(volatile uint32_t *)(uintptr_t)(a))
#define AD 0x40022000u
#define CYC R32(0xE0001004u)
/* pins without a known job that can reach the converter */
static const struct { uint8_t port, pin, ch; char name[4]; } in[ADC_PINS] = {
    {0, 0, 16, "PA0"}, {0, 2, 14, "PA2"}, {0, 3, 15, "PA3"}, {0, 4, 18, "PA4"},
    {0, 6, 3, "PA6"},  {2, 0, 10, "PC0"}, {2, 1, 11, "PC1"}, {2, 2, 12, "PC2"},
};
const char *adc_name(unsigned k) { return in[k].name; }

static uint32_t mode[2], pull[2];
static unsigned open;
#define BASE ((1u << 28) | (1u << 9))       /* regulator, boost for 16 MHz */
/* Change CR without disturbing the rest. Bits 22-27 say that the linearity
 * values are loaded; v0.3.40 wrote them as 0 and the converter then gave one
 * constant code. Bits 0-5 and 31 are commands: writing 0 to them does nothing. */
static void cmd(uint32_t bits) { R32(AD + 8u) = (R32(AD + 8u) & ~0x8000003Fu) | bits; }
static int wait_bit(uint32_t reg, uint32_t bit, uint32_t want) {
    uint32_t t = CYC;
    while ((R32(reg) & bit) != want) if (CYC - t > 19200000u) return 1;  /* 300 ms */
    return 0;
}
static void us(unsigned n) { uint32_t t = CYC; while (CYC - t < 64u * n) (void)0; }

int adc_begin(int linear) {
    if (open) return 0;
    R32(0x580244E0u) |= 5u;                 /* ports A and C */
    R32(0x580244D8u) |= 1u << 5;            /* ADC1/2 */
    (void)R32(0x580244D8u);
    for (unsigned i = 0; i < 2u; i++) {
        const uint32_t g = 0x58020000u + 0x800u * i;
        mode[i] = R32(g); pull[i] = R32(g + 12u);
    }
    for (unsigned k = 0; k < ADC_PINS; k++) {
        const uint32_t g = 0x58020000u + 0x400u * in[k].port, two = 3u << (2u * in[k].pin);
        R32(g + 12u) &= ~two;
        R32(g) |= two;                      /* analog */
    }
    open = 1;
    R32(AD + 0x308u) = 3u << 16;            /* bus clock / 4 */
    R32(AD + 8u) = 0;                       /* leave deep power down */
    R32(AD + 8u) = 1u << 28;
    us(50);
    R32(AD + 8u) = BASE;
    /* offset, and linearity if asked. Without linearity PA6 at exactly half
     * scale reads as a constant, which can hide small signals. */
    R32(AD + 8u) = BASE | (1u << 31) | (linear ? 1u << 16 : 0u);
    if (wait_bit(AD + 8u, 1u << 31, 0)) return 1;
    us(5);
    R32(AD) = 1u;
    cmd(1u);                                /* enable */
    if (wait_bit(AD, 1u, 1u)) return 2;
    R32(AD + 12u) = (1u << 31) | (1u << 12); /* 16 bit, single, keep newest */
    R32(AD + 16u) = 0;
    R32(AD + 0x14u) = 0x1B6DB6DBu;          /* 16.5 clocks on every channel */
    R32(AD + 0x18u) = 0x1B6DB6DBu;
    return 0;
}
void adc_end(void) {
    if (!open) return;
    open = 0;
    if (R32(AD + 8u) & 1u) {
        cmd(2u);
        (void)wait_bit(AD + 8u, 1u, 0);
    }
    R32(AD + 8u) = 0;
    R32(AD + 8u) = 1u << 29;
    for (unsigned k = 0; k < ADC_PINS; k++) {
        const uint32_t g = 0x58020000u + 0x400u * in[k].port, two = 3u << (2u * in[k].pin);
        R32(g + 12u) = (R32(g + 12u) & ~two) | (pull[in[k].port / 2u] & two);
        R32(g) = (R32(g) & ~two) | (mode[in[k].port / 2u] & two);
    }
}
static unsigned s_lo, s_hi;
void adc_span(unsigned *lo, unsigned *hi, unsigned *cr) { *lo = s_lo; *hi = s_hi; *cr = R32(AD + 8u); }
static int mag(int v) { return v < 0 ? -v : v; }
static unsigned len;
static uint16_t win[N];          /* Hann window, 256 = 1 */
static uint32_t first;
static int re, im;
void adc_length(unsigned n) {
    len = n;
    /* sin(pi x) = 16 x (1 - x) / (5 - 4 x (1 - x)), good to 0.2 % */
    for (unsigned i = 0; i < n; i++) {
        unsigned x = (2u * i + 1u) * 2048u / n;            /* 0 to 4096 */
        unsigned q = x * (4096u - x) / 4096u;              /* 0 to 1024 */
        unsigned y = 16u * q * 1024u / (5u * 4096u - 4u * q);
        win[i] = (uint16_t)((y * y + 2048u) / 4096u);
    }
}
static unsigned root(uint32_t n) {
    unsigned r = 0;
    for (unsigned b = 1u << 15; b; b >>= 1) if ((r | b) * (r | b) <= n) r |= b;
    return r;
}
static unsigned length(int a, int b) {        /* sqrt(a2 + b2) */
    unsigned x = (unsigned)mag(a), y = (unsigned)mag(b), k = 0;
    while ((x | y) >> 15) { x = (x + 1u) >> 1; y = (y + 1u) >> 1; k++; }
    return root(x * x + y * y) << k;
}
unsigned adc_phase(uint32_t *when) {
    static const uint16_t step[15] = {8192, 4836, 2555, 1297, 651, 326, 163, 81, 41, 20, 10, 5, 3, 1, 1};
    int x = re, y = im;
    unsigned p = 0;
    *when = first;
    while ((mag(x) | mag(y)) >> 28) { x /= 2; y /= 2; }
    while ((x || y) && !((mag(x) | mag(y)) >> 27)) { x *= 2; y *= 2; }
    if (x < 0) { x = -x; y = -y; p = 32768u; }
    for (unsigned k = 0; k < 15u; k++) {
        int dx = x >> k, dy = y >> k;
        if (y > 0) { x += dy; y -= dx; p += step[k]; } else { x -= dy; y += dx; p -= step[k]; }
    }
    return p & 65535u;
}
static const signed char wave[20] = {0,31,59,81,95,100,95,81,59,31,0,-31,-59,-81,-95,-100,-95,-81,-59,-31};
static uint16_t s[N];
static void sample(unsigned k, unsigned n) {
    R32(AD + 0x1Cu) = 1u << in[k].ch;
    R32(AD + 0x30u) = (uint32_t)in[k].ch << 6;
    (void)R32(AD + 0x40u);
    uint32_t t = CYC;
    for (unsigned i = 0; i < n + 4u; i++) {
        while (CYC - t < 640u) (void)0;
        t += 640u;
        if (i == 4u) first = t;
        cmd(4u);                            /* start */
        uint32_t w = CYC;
        while (!(R32(AD) & 4u)) if (CYC - w > 640u) break;
        unsigned v = R32(AD + 0x40u) & 0xFFFFu;
        if (i >= 4u) s[i - 4u] = (uint16_t)v;
        tick();
    }
}
void adc_trace(unsigned k, unsigned *out) {
    sample(k, 400);
    for (unsigned j = 0; j < 20u; j++) {
        const uint16_t *q = s + 20u * j;
        int a = 0, b = 0;                   /* whole cycles, so the DC level drops out */
        for (unsigned i = 0; i < 20u; i++) { a += (int)q[i] * wave[i]; b += (int)q[i] * wave[(i + 5u) % 20u]; }
        out[j] = length(a, b) / 100u;
    }
}
void adc_read(unsigned k, unsigned *tone, unsigned *rms, unsigned *dc) {
    if (!len) adc_length(N);
    const unsigned n = len;
    sample(k, n);
    unsigned sum = 0, dev = 0;
    int a = 0, b = 0;
    s_lo = 65535u; s_hi = 0;
    for (unsigned i = 0; i < n; i++) {
        sum += s[i];
        if (s[i] < s_lo) s_lo = s[i];
        if (s[i] > s_hi) s_hi = s[i];
    }
    const int m = (int)(sum / n);
    for (unsigned i = 0; i < n; i++) {
        int d = (int)s[i] - m;
        const int w = d * (int)win[i];              /* at most 2^23 */
        a += w * wave[i % 20u] / 64; b += w * wave[(i + 5u) % 20u] / 64;
        dev += (unsigned)mag(d);
    }
    re = a; im = b;
    *tone = (length(a, b) + 5u * n) / (10u * n);     /* window and mixing: amplitude x 100 x n */
    *rms = dev / (n / 10u);
    *dc = (unsigned)m;
}

static unsigned one(void) {
    uint32_t w = CYC;
    while (!(R32(AD) & 4u)) if (CYC - w > 640u) break;
    return R32(AD + 0x40u) & 0xFFFFu;
}
static unsigned late, longest[2];
unsigned adc_late(void) { return late; }
unsigned adc_longest(unsigned part) { const unsigned v = longest[part]; longest[part] = 0; return v; }
/* The receiver tone carries short upward spikes, about 140 counts, in one sample
 * of eight to four, whatever U9 does: some switching supply on the board
 * [measured 2026-12-31]. So each reading is a burst of five samples, and the two
 * highest do not count. out gets twice the mean of the others. ramp: 0 = every
 * 28 us, 1 = every 44 us with a step of U9 after the burst. */
void adc_pairs(unsigned k, uint32_t *out, unsigned n, int ramp) {
    R32(AD + 0x1Cu) = 1u << in[k].ch;
    R32(AD + 0x30u) = (uint32_t)in[k].ch << 6;
    (void)R32(AD + 0x40u);
    const uint32_t wait = ramp ? 64u * 44u : 64u * 28u;
    uint32_t t = CYC, used;
    for (unsigned i = 0; i < n; i++) {
        unsigned sum = 0, top = 0, next = 0;
        for (unsigned j = 0; j < 5u; j++) {
            cmd(4u);
            const unsigned v = one();
            sum += v;
            if (v > top) { next = top; top = v; } else if (v > next) next = v;
        }
        out[i] = (sum - top - next) * 2u / 3u;
        used = CYC - t;
        if (used > longest[0]) longest[0] = used;
        if (ramp) { synth_ramp_a(); synth_ramp_b(); }
        tick();
        used = CYC - t;
        if (used > longest[1]) longest[1] = used;
        if (used > wait) { late++; t = CYC; continue; }
        while (CYC - t < wait) (void)0;
        t += wait;
    }
}
/* Single samples as fast as they come, two in a word. Returns ns from one to the next. */
unsigned adc_fast(unsigned k, uint32_t *out, unsigned n) {
    R32(AD + 0x1Cu) = 1u << in[k].ch;
    R32(AD + 0x30u) = (uint32_t)in[k].ch << 6;
    (void)R32(AD + 0x40u);
    const uint32_t t = CYC;
    for (unsigned i = 0; i < n; i++) {
        cmd(4u); const unsigned v = one();
        cmd(4u); out[i] = v | one() << 16;
    }
    const uint32_t used = CYC - t;
    tick();
    return used / (2u * n) * 1000u / 64u;
}
