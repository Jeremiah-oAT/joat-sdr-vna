/* Live sweep on the screen. GPL-3.0-or-later.
 *
 * U4 output A sends, U9 output A runs 45 MHz above it, U7 gives the second
 * mixer 45.005 MHz, and PA6 gets a 5 kHz tone. Paths found on JoAT's bench,
 * 2026-12-28. Three readings per point: reference, reflection, RX port.
 * JoAT approved 100 MHz to 3 GHz at the lowest power, running until stopped.
 *
 * Calibration: open, short and load on TX give the three error terms of the
 * reflection side; a cable from TX to RX sets the RX side to 1. The pieces are
 * taken as perfect. A smaller range inside a calibrated one is interpolated.
 * The top button always switches the signal off during a sweep.
 *
 * Phase: the converter runs on the STM32's own oscillator, up to 1 % off the
 * 24 MHz that makes the tone. So the reference is read before and after the
 * other two, and the tone's own advance between the two gives the exact rate.
 */
#include <stdint.h>
#include "vna.h"
#include "synth.h"
#include "screen.h"
#include "fmc.h"
#include "rfsw.h"
#include "adc.h"
#include "usb.h"
#include "store.h"
#include "dfu.h"
#define POINTS 101u
#define F_MIN 25u
#define F_MAX 5950u
#define IF_MHZ 45u
#define SPAN_MIN 100u
#define PA6 4u                      /* index in adc.c */
#define BLACK 0x0000u
#define WHITE 0xFFFFu
#define GREEN 0x07E0u
#define CYAN  0x07FFu
#define AMBER 0xFD20u
#define GREY  0x8410u
#define DARK  0x2945u
#define RED   0xF800u
#define BOX   0x33B3u               /* button outline, as on the F V3 */
#define X0 60
#define DX 6
#define Y0 78
#define YH 360                      /* divides by 3, 4, 5 and 9 */

#ifdef HOST
void hw_us(unsigned n);
unsigned hw_buttons(void);
static void buttons_init(int up) { (void)up; }
static uint32_t hw_cycles(void) { return diag.heartbeat * 64000u; }
#else
#define R32(a) (*(volatile uint32_t *)(uintptr_t)(a))
static void hw_us(unsigned n) {
    uint32_t t = R32(0xE0001004u);
    while (R32(0xE0001004u) - t < 64u * n) (void)0;
}
static uint32_t hw_cycles(void) { return R32(0xE0001004u); }
static const struct { uint8_t port, pin; } button[4] = {{3, 12}, {0, 9}, {2, 11}, {3, 2}};
static void buttons_init(int up) {
    for (unsigned k = 0; k < 4u; k++) {
        const uint32_t g = 0x58020000u + 0x400u * button[k].port, two = 3u << (2u * button[k].pin);
        R32(g) &= ~two;
        R32(g + 12u) = (R32(g + 12u) & ~two) | (up ? 1u << (2u * button[k].pin) : 0u);
    }
}
static unsigned hw_buttons(void) {
    unsigned n = 0;
    for (unsigned k = 0; k < 4u; k++) n |= (unsigned)!((R32(0x58020000u + 0x400u * button[k].port + 16u) >> button[k].pin) & 1u) << k;
    return n;
}
#endif

/* 24 for the RX port since v0.3.51 (was 23): U35 = 1 keeps the reflected signal
 * out, about 25 dB less leakage at 3.3 and 4 GHz, same level. */
static const uint8_t path[4] = {25, 17, 24, 25};   /* reference, reflection, RX port, reference */
static uint16_t ang[POINTS][2];                /* against the reference, 65536 = one turn */
static unsigned p_at[4], have_rate;
static uint32_t t_at[4];
static int rate;                               /* tone error in 1/262144 turn per 10 ms */
static unsigned ref1;
static unsigned v[POINTS][3];                  /* tenths of a count; [0] = 0: no reading */
typedef struct { float re, im; } Cx;
enum { C_OPEN, C_SHORT, C_LOAD, C_THRU, C_N, C_LEAK = C_N, C_FLOOR };
/* What is saved. Two ways to leak to the RX port inside the unit: C_LEAK is a
 * share of the reflected signal, C_FLOOR is always there. */
static struct { Cx piece[C_N + 2][POINTS]; uint32_t spare[4]; } kept;
_Static_assert(sizeof kept == 1216u * 4u, "the store wants a multiple of 8 words");
#define std kept.piece
static Cx sum_[POINTS], other[POINTS];         /* the piece, and the port that is not calibrated in this step */
static Cx leak_n[POINTS], leak_g[POINTS], leak_r[POINTS];   /* least squares over open, short and load */
static float leak_d[POINTS], leak_t[POINTS];
static Cx rx_with[POINTS];                     /* the reflection at the time of the RX reading */
static unsigned cal_ok, cal0, cal1;            /* finished, and its range */
static unsigned cal_step, cal_run;             /* 1-4 asking; cal_run: sweeps still to add + 1 */
static unsigned view;                          /* 0 levels, 1 SWR, 2 Smith chart */
static short old_x[POINTS], old_y[POINTS];     /* Smith trace on the screen */
static unsigned f0, f1;
static unsigned on, phase, pt, tries, missed, pressed, sweeps, data_row;
static unsigned bad_total, worst_ms;
static uint32_t t0, t_sweep, t_data;
static int prev_x, prev_y;
static unsigned held, fired;
/* Fast: 1 ms a reading after 0.25 ms for the switches, 0.65 ms after tuning.
 * Measured on 2026-12-30 at 274, 1086, 1347 and 1927 MHz: steady after 0.2 and
 * 0.4 ms. Fine: 2 ms after 1 ms, as up to v0.3.47. */
static unsigned fine, brief, draw;             /* brief: RX port skipped at this point. draw: point still to be drawn + 1 */
enum { T_TUNE, T_LOCK, T_READ, T_DRAW, T_N };
static uint32_t spent[T_N], spent_all;         /* cycles, for VNA:TIME */
static unsigned spent_n, sweep_ms, settle_row;
static uint32_t lap(unsigned k, uint32_t from) { const uint32_t n = hw_cycles(); spent[k] += (n - from) / 64u; return n; }

static char *put(char *p, const char *s) { while (*s) *p++ = *s++; *p = 0; return p; }
static char *dec(char *p, unsigned n) {
    char q[10]; unsigned k = 0;
    do { q[k++] = (char)('0' + n % 10u); n /= 10u; } while (n);
    while (k) *p++ = q[--k];
    *p = 0;
    return p;
}
static char *tenths(char *p, int n) {
    if (n < 0) { *p++ = '-'; n = -n; }
    p = dec(p, (unsigned)n / 10u); *p++ = '.'; *p++ = (char)('0' + n % 10); *p = 0;
    return p;
}
static unsigned mhz_in(unsigned a, unsigned b, unsigned i) { return a + ((b - a) * i + 50u) / 100u; }
static unsigned mhz(unsigned i) { return mhz_in(f0, f1, i); }
/* Sender and mixer in 1/16 MHz. At 45, 90 and some other multiples of 5 their
 * harmonics land on the 45 MHz inside the receiver, so go 1/16 MHz beside. */
static void tune(unsigned f) {
    const unsigned n = f * 16u + (f < 200u && f % 5u == 0u);
    synth_tune(0, n); synth_tune(1, n + IF_MHZ * 16u);
}

/* ---- numbers ------------------------------------------------------------ */
static Cx cx(float a, float b) { Cx z; z.re = a; z.im = b; return z; }
static Cx sub(Cx a, Cx b) { return cx(a.re - b.re, a.im - b.im); }
static Cx add(Cx a, Cx b) { return cx(a.re + b.re, a.im + b.im); }
static Cx mul(Cx a, Cx b) { return cx(a.re * b.re - a.im * b.im, a.re * b.im + a.im * b.re); }
static float pow2(Cx a) { return a.re * a.re + a.im * a.im; }
static Cx quot(Cx a, Cx b) {
    float d = pow2(b);
    if (d < 1e-12f) d = 1e-12f;
    return cx((a.re * b.re + a.im * b.im) / d, (a.im * b.re - a.re * b.im) / d);
}
static float sine(unsigned a) {                 /* 65536 = one turn */
    int t = (int)(a & 65535u);
    if (t > 49152) t -= 65536;
    else if (t > 16384) t = 32768 - t;
    const float x = (float)t * 9.58737992e-5f, q = x * x;
    return x * (1.f - q / 6.f * (1.f - q / 20.f * (1.f - q / 42.f * (1.f - q / 72.f))));
}
static int db(Cx a) {                           /* tenths of a dB */
    union { float f; uint32_t u; } p;
    p.f = pow2(a);
    if (p.f < 1e-10f) return -1000;
    const int e = (int)(p.u >> 23) - 127;
    p.u = (p.u & 0x7FFFFFu) | 0x3F800000u;
    /* log2(1 + m), exact at both ends, good to 0.001 dB */
    const float m = p.f - 1.f;
    const float l = (float)e + m + m * (1.f - m) * (0.442502f + m * (-0.275166f + m * (0.180576f + m * (-0.094256f + m * (0.025126f)))));
    const float t = l * 30.103f;
    return (int)(t < 0 ? t - 0.5f : t + 0.5f);
}
static float swr(Cx g) {
    float a = __builtin_sqrtf(pow2(g));
    if (a > 0.98f) a = 0.98f;
    return (1.f + a) / (1.f - a);
}
static Cx raw(unsigned i, unsigned k) {         /* k: 0 reflection, 1 RX port */
    const float a = (float)v[i][k + 1u] / (float)v[i][0];
    return cx(a * sine(ang[i][k] + 16384u), a * sine(ang[i][k]));
}
static unsigned calibrated(void) { return cal_ok && f0 >= cal0 && f1 <= cal1; }
static Cx piece(unsigned s, unsigned i) {       /* a calibration piece at the frequency of point i */
    const unsigned f = mhz(i);
    unsigned k = (f - cal0) * 100u / (cal1 - cal0);
    if (k > POINTS - 2u) k = POINTS - 2u;
    while (k && mhz_in(cal0, cal1, k) > f) k--;             /* the steps are rounded to whole MHz */
    while (k < POINTS - 2u && mhz_in(cal0, cal1, k + 1u) <= f) k++;
    const unsigned a0 = mhz_in(cal0, cal1, k), a1 = mhz_in(cal0, cal1, k + 1u);
    const float t = (float)(f - a0) / (float)(a1 - a0);
    const Cx a = std[s][k], b = std[s][k + 1u];
    return cx(a.re + (b.re - a.re) * t, a.im + (b.im - a.im) * t);
}
static Cx s11(unsigned i) {
    Cx m = raw(i, 0);
    if (!calibrated()) return m;
    const Cx l = piece(C_LOAD, i), a = sub(piece(C_OPEN, i), l), b = sub(piece(C_SHORT, i), l);
    const Cx e11 = quot(add(a, b), sub(a, b)), er = mul(a, sub(cx(1, 0), e11));
    m = sub(m, l);
    return quot(m, add(er, mul(e11, m)));
}
static Cx s21(unsigned i) {
    return calibrated() ? quot(sub(sub(raw(i, 1), piece(C_FLOOR, i)), mul(piece(C_LEAK, i), rx_with[i])), piece(C_THRU, i)) : raw(i, 1);
}

/* ---- phase -------------------------------------------------------------- */
static int wrap(int a) { a &= 65535; return a > 32767 ? a - 65536 : a; }
/* phase gained from reading a to reading b beyond the nominal 5 kHz */
static int extra(unsigned a, unsigned b) {
    const uint32_t d = t_at[b] - t_at[a];
    return wrap((int)(p_at[b] - p_at[a]) - (int)((d % 12800u) * 128u / 25u));
}
static void first_rate(void) {                  /* two reads close together: no doubt about whole turns */
    unsigned q, all, dc;
    adc_read(PA6, &q, &all, &dc); p_at[0] = adc_phase(&t_at[0]);
    adc_read(PA6, &q, &all, &dc); p_at[1] = adc_phase(&t_at[1]);
    if (q < 200u) return;
    rate = extra(0, 1) * 4 * 100 / (int)((t_at[1] - t_at[0]) / 6400u);
    have_rate = 1;
}
static void angles(void) {
    const int d = (int)((t_at[3] - t_at[0]) / 64u);                       /* us */
    const int guess = rate / 4 * d / 10000;
    const int gain = guess + wrap(extra(0, 3) - guess);                   /* over the whole point */
    rate = gain * 4000 / (d / 10);
    for (unsigned k = 0; k < (brief ? 1u : 2u); k++) {
        const int part = gain * ((int)((t_at[k + 1u] - t_at[0]) / 64u) / 4) / (d / 4);
        ang[pt][k] = (uint16_t)(extra(0, k + 1u) - part);
    }
}
static char *degrees(char *p, unsigned a) { return tenths(p, (wrap((int)a) * 225 + (wrap((int)a) < 0 ? -2048 : 2048)) / 4096); }

/* ---- picture ------------------------------------------------------------ */
/* Buttons sit at the right edge of the screen, so each gets a label there. */
/* from M_SIG on: receive only, see sigint.inc */
enum { M_HOME, M_TOOLS, M_UPDATE, M_SWEEP, M_MENU, M_MORE, M_MARK, M_CAL, M_SIG, M_SIGM, M_FOX, M_FOXF };
static unsigned mode;
static unsigned band;                          /* index in bands[]; BANDS = set from the terminal */
static const struct { uint16_t a, b; const char *name; } bands[] = {
    {25, 5950, "FULL"}, {100, 3000, "100-3000"}, {25, 125, "VHF LOW"}, {100, 200, "2M"}, {400, 500, "70CM"},
    {850, 950, "LORA 915"}, {1040, 1140, "ADSB"}, {1200, 1300, "23CM"}, {1525, 1625, "GPS"},
    {2400, 2500, "WIFI 2.4"}, {5150, 5850, "WIFI 5"}, {5645, 5945, "FPV 5.8"},
};
#define BANDS (sizeof bands / sizeof bands[0])
static unsigned scale_db, scale_swr;
static const struct { short top, step, n; const char *name; } sdb[3] = {
    {10, 10, 9, "10 - -80"}, {10, 10, 5, "10 - -40"}, {5, 5, 5, "5 - -20"}};
static const struct { unsigned char top, n; const char *name; } sswr[4] = {
    {3, 4, "1-3"}, {5, 4, "1-5"}, {10, 3, "1-10"}, {2, 4, "1-2"}};
static int mk, mk_auto;                        /* set by hand, or the lowest reflection; -1 = none. range() sets both */
static const char *note;                       /* replaces the bottom line once */
#define KX 680
#define KW 116
#define KH 64
#define CX 360
#define CY 262
#define CR 174
static const short key_y[4] = {16, 147, 278, 409};

static int marker(void) { return mk >= 0 ? mk : mk_auto; }
static int clip(int y) { return y < Y0 ? Y0 : y > Y0 + YH ? Y0 + YH : y; }
static int y_db(int d) {
    return clip(Y0 + (sdb[scale_db].top * 10 - d) * YH / (sdb[scale_db].step * sdb[scale_db].n * 10));
}
static int y_swr(float w) { return clip(Y0 + YH - (int)((w - 1.f) * (float)YH / (float)(sswr[scale_swr].top - 1))); }
static void strip(int x, int w, int bar) {
    const int n = view ? sswr[scale_swr].n : sdb[scale_db].n;
    screen_fill(x, Y0, w, YH + 1, BLACK);
    for (int k = 0; k <= n; k++) screen_fill(x, Y0 + YH / n * k, w, 1, DARK);
    screen_fill(x, view ? y_swr(2.f) : y_db(0), w, 1, GREY);
    if (bar) screen_fill(x + w - 1, Y0, 1, YH + 1, DARK);
}
static void line(int x, int ya, int yb, uint16_t c) {
    for (int k = 0; k < DX; k++) {
        int p = ya + (yb - ya) * k / DX, q = ya + (yb - ya) * (k + 1) / DX;
        int top = p < q ? p : q, h = (p < q ? q - p : p - q) + 2;
        if (top + h > Y0 + YH + 1) h = Y0 + YH + 1 - top;
        screen_fill(x + k, top, 1, h, c);
    }
}
/* Taking a line away: background again, with the grid lines it covered. */
static void unline(int x, int ya, int yb, uint16_t last) {
    const int n = view ? sswr[scale_swr].n : sdb[scale_db].n, r = view ? y_swr(2.f) : y_db(0);
    for (int k = 0; k < DX; k++) {
        int p = ya + (yb - ya) * k / DX, q = ya + (yb - ya) * (k + 1) / DX;
        int top = p < q ? p : q, h = (p < q ? q - p : p - q) + 2;
        if (top + h > Y0 + YH + 1) h = Y0 + YH + 1 - top;
        if (k == DX - 1 && last) { screen_fill(x + k, top, 1, h, last); continue; }
        screen_fill(x + k, top, 1, h, BLACK);
        for (int g = 0; g <= n; g++) { const int y = Y0 + YH / n * g; if (y >= top && y < top + h) screen_fill(x + k, y, 1, 1, DARK); }
        if (r >= top && r < top + h) screen_fill(x + k, r, 1, 1, GREY);
    }
}
static short was_a[2][POINTS], was_b[2][POINTS];   /* the lines on the screen now; was_a -1 = none */
static void lines(unsigned i) {
    const int x = X0 + (int)(i - 1u) * DX + 1;
    for (unsigned t = 0; t < 2u; t++) {
        was_a[t][i] = -1;
        if (!v[i][0] || !v[i - 1u][0] || (t && view)) continue;
        const Cx a = t ? s21(i - 1u) : s11(i - 1u), b = t ? s21(i) : s11(i);
        was_a[t][i] = (short)(view ? y_swr(swr(a)) : y_db(db(a)));
        was_b[t][i] = (short)(view ? y_swr(swr(b)) : y_db(db(b)));
        line(x, was_a[t][i], was_b[t][i], t ? CYAN : AMBER);
    }
}
static void refresh(unsigned i) {               /* the newest point, on a strip that is already there */
    if (!i || i >= POINTS) return;
    const int x = X0 + (int)(i - 1u) * DX + 1;
    const uint16_t last = marker() == (int)i ? GREEN : i % 10u == 0u ? DARK : 0;
    for (unsigned t = 0; t < 2u; t++) if (was_a[t][i] >= 0) unline(x, was_a[t][i], was_b[t][i], last);
    lines(i);
}
/* the piece of picture between points i-1 and i, from the stored readings */
static void seg(unsigned i) {
    if (!i || i >= POINTS || view == 2u) return;
    const int x = X0 + (int)(i - 1u) * DX + 1, m = marker();
    strip(x, DX, i % 10u == 0u);
    if (m == (int)i) screen_fill(x + DX - 1, Y0, 1, YH + 1, GREEN);
    if (i == 1u) screen_fill(X0, Y0, 1, YH + 1, m == 0 ? GREEN : DARK);
    lines(i);
}
static void slant(int xa, int ya, int xb, int yb, uint16_t c) {
    int dx = xb - xa, dy = yb - ya;
    int n = dx < 0 ? -dx : dx, m = dy < 0 ? -dy : dy;
    if (m > n) n = m;
    if (!n) n = 1;
    for (int k = 0; k <= n; k++) screen_fill(xa + dx * k / n, ya + dy * k / n, 2, 2, c);
}
/* Circle in the reflection plane, only the part inside the chart. */
static void ring(float x, float y, float rad, uint16_t c) {
    const unsigned n = (unsigned)(rad * 1300.f) + 40u;
    for (unsigned k = 0; k < n; k++) {
        const unsigned a = k * 65536u / n;
        const float u = x + rad * sine(a + 16384u), w = y + rad * sine(a);
        if (u * u + w * w > 1.001f) continue;
        screen_fill(CX + (int)(u * CR), CY - (int)(w * CR), 1, 1, c);
    }
}
static void chart(void) {
    static const float val[3] = {0.4f, 1.f, 2.5f};
    ring(0, 0, 1.f, GREY);
    screen_fill(CX - CR, CY, 2 * CR, 1, DARK);
    for (unsigned k = 0; k < 3u; k++) {
        const float q = val[k];
        ring(q / (1.f + q), 0, 1.f / (1.f + q), k == 1u ? GREY : DARK);
        ring(1.f, 1.f / q, 1.f / q, DARK);
        ring(1.f, -1.f / q, 1.f / q, DARK);
    }
}
static unsigned best(void) {                    /* lowest reflection */
    unsigned at = POINTS;
    float low = 1e9f;
    for (unsigned i = 0; i < POINTS; i++) if (v[i][0]) {
        const float q = pow2(s11(i));
        if (q < low) { low = q; at = i; }
    }
    return at;
}
static char *hundredths(char *p, float a) {
    unsigned n = (unsigned)(a * 100.f + 0.5f);
    p = dec(p, n / 100u); *p++ = '.'; *p++ = (char)('0' + n / 10u % 10u); *p++ = (char)('0' + n % 10u); *p = 0;
    return p;
}
static int whole(float a) { return (int)(a < 0 ? a - 0.5f : a + 0.5f); }

static void key(unsigned k, const char *a, const char *b, uint16_t c) {
    const int y = key_y[k];
    screen_fill(KX, y, KW, KH, a[0] ? BOX : BLACK);
    screen_fill(KX + 2, y + 2, KW - 4, KH - 4, BLACK);
    int n = 0, m = 0;
    while (a[n]) n++;
    while (b[m]) m++;
    screen_text(KX + (KW - 12 * n) / 2, y + (m ? 13 : 25), a, 2, c);
    if (m) screen_text(KX + (KW - 12 * m) / 2, y + 36, b, 2, WHITE);
}
static const char *band_name(void) { return band < BANDS ? bands[band].name : "CUSTOM"; }
static void keys(void) {
    static const char *const vn[3] = {"LEVELS", "SWR", "SMITH"};
    const char *scale = view == 2u ? "FULL" : view ? sswr[scale_swr].name : sdb[scale_db].name;
    if (mode >= M_SWEEP && mode < M_SIG) key(0, on ? "STOP" : "RUN", "", on ? RED : GREEN);
    switch (mode) {
    case M_HOME:   key(0, "START", "", GREEN); key(1, "BAND", band_name(), CYAN); key(2, "SIGINT", "FOX HUNT", CYAN); key(3, "TOOLS", "", CYAN); break;
    case M_TOOLS:  key(0, "CALIBRATE", "", CYAN); key(1, "USB", "UPDATE", CYAN); key(2, "SPEED", fine ? "FINE" : "FAST", CYAN); key(3, "BACK", "", CYAN); break;
    case M_UPDATE: key(0, "", "", CYAN); key(1, "YES", "RESTART", AMBER); key(2, "", "", CYAN); key(3, "NO", "BACK", CYAN); break;
    case M_SWEEP:  key(1, "VIEW", vn[view], CYAN); key(2, "MARKER", mk >= 0 ? "SET" : "BEST", CYAN); key(3, on ? "MENU" : "HOME", "", CYAN); break;
    case M_MENU:   key(1, "BAND", band_name(), CYAN); key(2, "SCALE", scale, CYAN); key(3, "MORE", "", CYAN); break;
    case M_MORE:   key(1, "CALIBRATE", "", CYAN); key(2, "MARKER", "TO BEST", CYAN); key(3, "BACK", "", CYAN); break;
    case M_MARK:   key(1, "< LEFT", "", CYAN); key(2, "RIGHT >", "", CYAN); key(3, "DONE", "", CYAN); break;
    case M_CAL:    key(1, cal_run ? "WAIT" : "MEASURE", "", cal_run ? GREY : AMBER); key(2, "", "", CYAN); key(3, "CANCEL", "", CYAN); break;
    }
}
static void live(void) {                        /* everything but the plot */
    static const char *const ask[5] = {"", "OPEN PIECE ON TX, RX EMPTY", "SHORT PIECE ON TX, RX EMPTY", "50 OHM LOAD ON TX, RX EMPTY", "CONNECT THE CABLE FROM TX TO RX"};
    char b[64], *p = b;
    if (mode < M_SWEEP || mode >= M_SIG) return;
    keys();
    screen_fill(506, 10, 166, 16, BLACK);
    screen_text(calibrated() ? 542 : 506, 10, calibrated() ? "CAL" : "NO CAL", 2, calibrated() ? GREEN : AMBER);
    screen_text(600, 10, on ? "LIVE" : "OFF", 2, on ? GREEN : GREY);
    screen_fill(0, 463, 672, 16, BLACK);
    if (note) { screen_text(X0, 463, note, 2, RED); note = 0; return; }
    if (!cal_step) return;
    p = put(p, "CAL "); p = dec(p, cal_step); p = put(p, " OF 4: ");
    if (cal_run) { p = put(p, "MEASURING, DO NOT TOUCH... "); dec(p, cal_run); }
    else put(p, ask[cal_step]);
    screen_text(X0, 463, b, 2, AMBER);
}
static void summary(void) {                     /* the numbers at the marker */
    char b[64], *p;
    const int m = marker();
    screen_fill(X0, 36, 612, 38, BLACK);
    if (m < 0 || !v[m][0]) return;
    const Cx g = s11((unsigned)m), z = quot(add(cx(1, 0), g), sub(cx(1, 0), g));
    int x = whole(z.im * 50.f), r = whole(z.re * 50.f);
    if (x > 9999) x = 9999;
    if (x < -9999) x = -9999;
    if (r > 9999) r = 9999;
    p = put(b, mk >= 0 ? "MARK " : "BEST "); p = dec(p, mhz((unsigned)m)); put(p, " MHZ");
    screen_text(X0, 36, b, 2, mk >= 0 ? GREEN : WHITE);
    p = put(b, "SWR "); p = pow2(g) > 0.96f ? put(p, "OVER 50") : hundredths(p, swr(g)); p = put(p, "  "); p = tenths(p, db(g)); put(p, " DB");
    screen_text(X0 + 216, 36, b, 2, AMBER);
    p = put(b, "Z "); p = dec(p, (unsigned)(r < 0 ? 0 : r)); p = put(p, x < 0 ? " - J" : " + J");
    p = dec(p, (unsigned)(x < 0 ? -x : x)); put(p, " OHM");
    screen_text(X0, 56, b, 2, WHITE);
    p = put(b, "TX TO RX "); p = tenths(p, db(s21((unsigned)m))); put(p, " DB");
    screen_text(X0 + 276, 56, b, 2, CYAN);
}
static int mark_x, mark_y;
static void spot(int x, int y, uint16_t c) { screen_fill(x - 3, y - 3, 8, 8, c); }
/* Smith chart, once a sweep: repair the grid, then the whole trace and a mark. */
static void smith_finish(void) {
    const int m = marker();
    if (view != 2u) return;
    spot(mark_x, mark_y, BLACK);
    chart();
    for (unsigned i = 1; i < POINTS; i++)
        if (old_x[i] >= 0 && old_x[i - 1u] >= 0) slant(old_x[i - 1u], old_y[i - 1u], old_x[i], old_y[i], AMBER);
    if (m < 0 || old_x[m] < 0) return;
    mark_x = old_x[m]; mark_y = old_y[m];
    spot(mark_x, mark_y, mk >= 0 ? GREEN : WHITE);
}
static void plot(void) {                        /* the newest point */
    if (view != 2u) { refresh(pt); return; }
    int x = -1, y = 0;
    if (v[pt][0]) {
        Cx g = s11(pt);
        const float a = __builtin_sqrtf(pow2(g));
        if (a > 1.02f) { g.re *= 1.02f / a; g.im *= 1.02f / a; }
        x = CX + whole(g.re * CR); y = CY - whole(g.im * CR);
    }
    /* the old segment ending here goes, the new one comes */
    if (pt && old_x[pt] >= 0 && prev_x >= 0) slant(prev_x, prev_y, old_x[pt], old_y[pt], BLACK);
    prev_x = old_x[pt]; prev_y = old_y[pt];
    old_x[pt] = (short)x; old_y[pt] = (short)y;
    if (pt && x >= 0 && old_x[pt - 1u] >= 0) slant(old_x[pt - 1u], old_y[pt - 1u], x, y, AMBER);
}
static void marker_moved(int was) {
    const int m = marker();
    if (view == 2u) smith_finish();
    else if (was != m) {
        if (was >= 0) seg(was ? (unsigned)was : 1u);
        if (m >= 0) seg(m ? (unsigned)m : 1u);
    }
    summary();
}
static void frame(void) {
    char b[40], *p;
    screen_fill(0, 0, 800, 480, BLACK);
    p = put(b, band_name()); p = put(p, "  "); p = dec(p, f0); *p++ = '-'; p = dec(p, f1); put(p, " MHZ");
    screen_text(X0, 6, b, 3, WHITE);
    mark_x = CX; mark_y = CY; prev_x = -1; draw = 0;
    for (unsigned i = 0; i < POINTS; i++) old_x[i] = was_a[0][i] = was_a[1][i] = -1;
    if (view == 2u) {
        chart();
        screen_text(CX - CR - 72, CY - 7, "SHORT", 2, GREY);
        screen_text(CX + CR + 16, CY - 7, "OPEN", 2, GREY);
    } else {
        const int n = view ? sswr[scale_swr].n : sdb[scale_db].n;
        for (int k = 0; k <= n; k++) {
            const int y = Y0 + YH / n * k - 7;
            p = b;
            if (view) { hundredths(b, (float)sswr[scale_swr].top - (float)(sswr[scale_swr].top - 1) * (float)k / (float)n); }
            else {
                int d = sdb[scale_db].top - sdb[scale_db].step * k;
                if (d < 0) { *p++ = '-'; d = -d; }
                dec(p, (unsigned)d);
            }
            int w = 0;
            while (b[w]) w++;
            screen_text(w > 4 ? 0 : X0 - 8 - 12 * w, y, b, 2, GREY);
        }
        for (unsigned k = 0; k <= 4u; k++) {
            dec(b, mhz(25u * k));
            screen_text(k == 4u ? 624 : X0 + (int)(25u * k) * DX - (k ? 18 : 0), 445, b, 2, GREY);
        }
        strip(X0, (int)(POINTS - 1u) * DX + 1, 0);
        const int m = marker();
        for (int i = 0; i < (int)POINTS; i++) if (i % 10 == 0 || i == m)
            screen_fill(X0 + i * DX, Y0, 1, YH + 1, i == m ? GREEN : DARK);
    }
    live();
}
/* Everything again from the stored readings. */
static void redraw(void) {
    const unsigned at = pt;
    frame();
    for (pt = view == 2u ? 0u : 1u; pt < POINTS; pt++) { if (view == 2u) plot(); else seg(pt); }
    pt = at;
    prev_x = -1;
    if (pt && view == 2u) { prev_x = old_x[pt - 1u]; prev_y = old_y[pt - 1u]; }
    summary();
    smith_finish();
}
static void home(void) {
    char b[48], *p;
    screen_fill(0, 0, 800, 480, BLACK);
    screen_text(X0, 24, "JOAT SDR VNA6", 6, WHITE);
    screen_text(X0, 80, "J0AT.COM   V0.3.54", 2, CYAN);
    if (mode == M_HOME) {
        screen_text(X0, 150, "BAND", 2, GREY);
        screen_text(X0, 174, band_name(), 6, GREEN);
        p = dec(b, f0); p = put(p, " - "); p = dec(p, f1); put(p, " MHZ");
        screen_text(X0, 236, b, 3, WHITE);
        if (calibrated()) { p = put(b, "CALIBRATED "); p = dec(p, cal0); *p++ = '-'; p = dec(p, cal1); put(p, " MHZ"); }
        else put(b, "NOT CALIBRATED FOR THIS BAND");
        screen_text(X0, 300, b, 2, calibrated() ? GREEN : AMBER);
        if (note) { screen_text(X0, 330, note, 2, RED); note = 0; }
        screen_text(X0, 440, "HOLD THE TOP BUTTON AT POWER-ON FOR USB UPDATE", 2, GREY);
    } else if (mode == M_TOOLS) {
        screen_text(X0, 150, "TOOLS", 4, AMBER);
        screen_text(X0, 210, "CALIBRATE: OPEN, SHORT, LOAD AND A CABLE", 2, WHITE);
        screen_text(X0, 240, "USB UPDATE: LOAD NEW FIRMWARE", 2, WHITE);
        screen_text(X0, 270, "SPEED: FAST, OR FINE FOR LESS NOISE", 2, WHITE);
    } else {
        screen_text(X0, 150, "USB UPDATE", 4, AMBER);
        screen_text(X0, 210, "THE VNA6 RESTARTS AND WAITS FOR A", 2, WHITE);
        screen_text(X0, 236, "NEW FILE, DROPPED ON A USB DRIVE.", 2, WHITE);
        screen_text(X0, 262, "THE CALIBRATION IS KEPT.", 2, WHITE);
    }
    keys();
}

/* ---- control ------------------------------------------------------------- */
void vna_closed(const char *why) {
    (void)why;
    on = 0;
    adc_end();
    adc_length(500);
    rfsw_restore();
    cal_step = cal_run = 0;
    if (clk_if(7, 0) < 0) usb_send_text("CLK ERR: off not confirmed, power off to be sure\r\n");
    if (mode >= M_SIG) { mode = M_HOME; if (screen_is_vna()) home(); }     /* SIGINT was stopped from outside */
    live();
}
static void range(unsigned a, unsigned b) {
    if (a != f0 || b != f1) mk = -1;
    f0 = a; f1 = b; mk_auto = -1;
    for (band = 0; band < BANDS && (bands[band].a != a || bands[band].b != b); band++) (void)0;
    for (unsigned i = 0; i < POINTS; i++) v[i][0] = 0;
}
static void start(unsigned a, unsigned b) {
    if (synth_busy()) { usb_send_text("VNA: busy\r\n"); return; }
    if (!screen_take()) { usb_send_text("VNA: the screen is not ready. Send LCD:HOME, wait 3 seconds, try again\r\n"); return; }
    range(a, b);
    buttons_init(1);
    screen_sample_init();
    rfsw_default();
    rfsw_save();
    int e = adc_begin(1), c = clk_if(7, 1);
    if (e || c != 1) {
        usb_send_text(e ? "VNA: converter failed\r\n" : "VNA: clock chip failed\r\n");
        adc_end(); (void)clk_if(7, 0); rfsw_restore();
        note = "HARDWARE FAULT, SEE THE TERMINAL";
        mode = M_SWEEP;
        frame();
        return;
    }
    adc_length(fine ? 200 : 100);                   /* 10 us each */
    if (!synth_vna_open()) { vna_closed(""); return; }
    for (unsigned k = 0; k < T_N; k++) spent[k] = 0;
    spent_n = 0; spent_all = hw_cycles();
    on = 1; phase = pt = tries = missed = sweeps = bad_total = worst_ms = 0;
    cal_step = cal_run = 0; mode = M_SWEEP; prev_x = -1;
    data_row = have_rate = 0;
    t_sweep = hw_cycles();
    frame();
    char m[120], *p = put(m, "VNA ON, U4 sends "); p = dec(p, f0); p = put(p, " to "); p = dec(p, f1);
    put(p, " MHz, lowest power. RF:OFF or the top button stops\r\n");
    usb_send_text(m);
}
static int num(const char **s, unsigned *n) {
    unsigned k = 0;
    for (*n = 0; **s >= '0' && **s <= '9' && k < 5u; (*s)++, k++) *n = *n * 10u + (unsigned)(**s - '0');
    return k > 0u;
}
static int same(const char *a, const char *b) { while (*a && *a == *b) { a++; b++; } return *a == *b; }
static unsigned data_kind;
static void next_view(void) {
    view = (view + 1u) % 3u;
    if (f1 && screen_is_vna() && mode >= M_SWEEP && mode < M_SIG) redraw();
}
static void say_step(void) {
    static const char *const m[5] = {"", "VNA CAL 1 of 4: open piece on TX, RX empty, then VNA:CAL or MEASURE\r\n",
        "VNA CAL 2 of 4: short piece on TX, RX empty, then VNA:CAL or MEASURE\r\n",
        "VNA CAL 3 of 4: 50 ohm load piece on TX, RX empty, then VNA:CAL or MEASURE\r\n",
        "VNA CAL 4 of 4: cable from TX to RX, then VNA:CAL or MEASURE\r\n"};
    usb_send_text(m[cal_step]);
}
#define CAL_SWEEPS (fine ? 3u : 6u)
static void cal_press(void) {
    if (!on) { usb_send_text("VNA: start the sweep first\r\n"); return; }
    if (cal_run) return;                            /* already measuring */
    if (store_busy()) { usb_send_text("VNA: still saving, try again in a few seconds\r\n"); return; }
    if (!cal_step) { cal_step = 1; mode = M_CAL; say_step(); live(); return; }
    cal_run = CAL_SWEEPS + 1u;                      /* the running sweep is not used */
    usb_send_text("VNA CAL measuring, do not touch\r\n");
    live();
}
static void cal_leave(int run);
static unsigned cal_btn;
static void cal_stop(const char *why) {
    cal_step = cal_run = 0;
    usb_send_text(why);
    live();
}
/* What arrives at RX with nothing on it: t = floor + leak x g, g being the
 * reflection. Three pieces give both, by least squares. Measured on 2026-12-30
 * over 25 to 5950 MHz: this takes the leakage down to the noise. If the pieces
 * do not agree, something was on RX and nothing is corrected. */
static void leak_find(void) {
    float rest = 0, all = 0;
    for (unsigned i = 0; i < POINTS; i++) {
        const Cx g = leak_g[i], r = leak_r[i], n = leak_n[i];
        const float d = leak_d[i] - pow2(g) / 3.f;
        Cx l = sub(n, mul(r, cx(g.re / 3.f, -g.im / 3.f)));
        l = d > 0 ? cx(l.re / d, l.im / d) : cx(0, 0);
        Cx f = sub(r, mul(l, g));
        f = cx(f.re / 3.f, f.im / 3.f);
        std[C_LEAK][i] = l; std[C_FLOOR][i] = f;
        rest += leak_t[i] - (f.re * r.re + f.im * r.im) - (l.re * n.re + l.im * n.im);
        all += leak_d[i];
    }
    if (rest < 3e-5f * all) return;                 /* -45 dB */
    for (unsigned i = 0; i < POINTS; i++) std[C_LEAK][i] = std[C_FLOOR][i] = cx(0, 0);
    usb_send_text("VNA CAL: RX was not empty, so its leakage is not corrected\r\n");
}
/* called at the end of every sweep */
static void cal_sweep(void) {
    if (!cal_run) return;
    const unsigned s = cal_step - 1u, k = s == C_THRU;
    if (cal_run <= CAL_SWEEPS) for (unsigned i = 0; i < POINTS; i++) {
        if (!v[i][0]) { cal_stop("VNA CAL failed: a frequency did not lock. Start again\r\n"); return; }
        sum_[i] = add(sum_[i], raw(i, k));
        other[i] = add(other[i], raw(i, !k));
    } else for (unsigned i = 0; i < POINTS; i++) sum_[i] = other[i] = cx(0, 0);
    if (--cal_run) { live(); return; }
    /* pieces that cannot be right are refused before anything is lost */
    unsigned odd = 0;
    for (unsigned i = 0; i < POINTS; i++) {
        const Cx m = cx(sum_[i].re / CAL_SWEEPS, sum_[i].im / CAL_SWEEPS);
        if (s == C_OPEN || s == C_SHORT) odd += pow2(m) < 0.09f;
        if (s == C_SHORT) odd += pow2(sub(m, std[C_OPEN][i])) < 0.25f;
        if (s == C_LOAD) odd += pow2(sub(m, std[C_OPEN][i])) < 0.09f || pow2(sub(m, std[C_SHORT][i])) < 0.09f;
        if (s == C_THRU) odd += pow2(m) < 0.01f;
    }
    if (odd > POINTS / 10u) {
        usb_send_text("VNA CAL: that does not look like the right piece. Check it and press again\r\n");
        note = "WRONG OR LOOSE PIECE? CHECK IT, THEN MEASURE";
        live();
        return;
    }
    if (!s) {
        cal_ok = 0; cal0 = f0; cal1 = f1;
        for (unsigned i = 0; i < POINTS; i++) { leak_n[i] = leak_g[i] = leak_r[i] = cx(0, 0); leak_d[i] = leak_t[i] = 0; }
    }
    for (unsigned i = 0; i < POINTS; i++) {
        const Cx a = cx(sum_[i].re / CAL_SWEEPS, sum_[i].im / CAL_SWEEPS), o = cx(other[i].re / CAL_SWEEPS, other[i].im / CAL_SWEEPS);
        if (s == C_THRU) { std[s][i] = sub(sub(a, std[C_FLOOR][i]), mul(std[C_LEAK][i], o)); continue; }
        std[s][i] = a;
        leak_n[i] = add(leak_n[i], mul(o, cx(a.re, -a.im)));
        leak_g[i] = add(leak_g[i], a); leak_r[i] = add(leak_r[i], o);
        leak_d[i] += pow2(a); leak_t[i] += pow2(o);
    }
    if (s == C_LOAD) leak_find();
    if (++cal_step <= C_N) { say_step(); live(); return; }
    cal_ok = 1;
    cal_stop(store_save((const uint32_t *)(const void *)&kept, sizeof kept / 4u, cal0, cal1)
             ? "VNA CAL done, saving\r\n" : "VNA CAL done, but it cannot be saved. Kept until power-off\r\n");
    if (cal_btn) cal_leave(1); else { mode = M_SWEEP; redraw(); }
}
/* ---- buttons ------------------------------------------------------------- */
static unsigned back0, back1;         /* started from a button: range to return to */
static void cal_leave(int run) {
    if (!cal_btn) { mode = M_SWEEP; live(); return; }
    cal_btn = 0;
    synth_rf_stop("calibration over");
    range(back0, back1);
    if (run) start(f0, f1); else { mode = M_SWEEP; frame(); }
}
static void cal_start(void) {                  /* always the full range, so every band is covered */
    if (store_busy()) { note = "STILL SAVING, TRY AGAIN IN A MOMENT"; if (mode < M_SWEEP) home(); else live(); return; }
    const unsigned a = f0, b = f1;
    synth_rf_stop("calibration");
    start(F_MIN, F_MAX);
    if (!on) return;
    back0 = a; back1 = b; cal_btn = 1;
    mode = M_CAL;
    cal_press();
}
static void next_band(void) {
    band = band + 1u >= BANDS ? 0u : band + 1u;
    const unsigned was = mode, run = on;
    if (run) synth_rf_stop("new band");
    range(bands[band].a, bands[band].b);
    if (was == M_HOME) { home(); return; }
    if (run) start(f0, f1);
    mode = was;
    if (run) live(); else frame();
}
static void next_scale(void) {
    if (view == 2u) return;
    if (view) scale_swr = (scale_swr + 1u) % 4u; else scale_db = (scale_db + 1u) % 3u;
    redraw();
}
static void move(int d) {
    const int was = marker();
    int m = was < 0 ? 50 : was + d;
    mk = m < 0 ? 0 : m > 100 ? 100 : m;
    marker_moved(was);
}
void vna_home(void) {
    mode = M_HOME; fired = 1; mk = -1;
    if (!f1) range(F_MIN, F_MAX);
    buttons_init(1);
    home();
}
#include "sigint.inc"
#ifndef HOST                                    /* the compiler calls these; there is no C library */
void __aeabi_memcpy(void *to, const void *from, unsigned n) { volatile uint8_t *a = to; const uint8_t *b = from; while (n--) *a++ = *b++; }
void __aeabi_memclr4(void *to, unsigned n) { volatile uint8_t *a = to; while (n--) *a++ = 0; }
#endif
static void go(unsigned m) { mode = m; if (m < M_SWEEP) home(); else live(); }
static void press(unsigned k) {
    if (mode >= M_SIG) { sg_press(k); return; }
    if (mode >= M_SWEEP && k == 0u) {           /* always the same: signal off or on */
        if (on) {
            const unsigned c = cal_btn;
            synth_rf_stop("button");
            if (c) cal_leave(0); else go(M_SWEEP);
        } else start(f0, f1);
        return;
    }
    switch (mode * 4u + k) {
    case M_HOME * 4 + 0: start(f0, f1); break;
    case M_HOME * 4 + 1: next_band(); break;
    case M_HOME * 4 + 2: (void)sg_start(); break;
    case M_HOME * 4 + 3: go(M_TOOLS); break;
    case M_TOOLS * 4 + 0: cal_start(); break;
    case M_TOOLS * 4 + 1: go(M_UPDATE); break;
    case M_TOOLS * 4 + 2: fine = !fine; keys(); break;
    case M_TOOLS * 4 + 3: case M_UPDATE * 4 + 3: go(M_HOME); break;
    case M_UPDATE * 4 + 1:
        if (store_busy()) { mode = M_HOME; note = "STILL SAVING, TRY AGAIN IN A MOMENT"; home(); }
        else dfu_request(0);
        break;
    case M_SWEEP * 4 + 1: next_view(); break;
    case M_SWEEP * 4 + 2: { const int was = marker(); if (mk < 0) mk = was < 0 ? 50 : was; go(M_MARK); marker_moved(was); } break;
    case M_SWEEP * 4 + 3: go(on ? M_MENU : M_HOME); break;
    case M_MENU * 4 + 1: next_band(); break;
    case M_MENU * 4 + 2: next_scale(); break;
    case M_MENU * 4 + 3: go(M_MORE); break;
    case M_MORE * 4 + 1: cal_start(); break;
    case M_MORE * 4 + 2: { const int was = marker(); mk = -1; go(M_SWEEP); marker_moved(was); } break;
    case M_MORE * 4 + 3: go(M_SWEEP); break;
    case M_MARK * 4 + 1: move(-1); break;
    case M_MARK * 4 + 2: move(1); break;
    case M_MARK * 4 + 3: go(M_SWEEP); break;
    case M_CAL * 4 + 1: cal_press(); break;
    case M_CAL * 4 + 3: cal_stop("VNA CAL cancelled\r\n"); cal_leave(1); break;
    default: break;
    }
}
/* 1 = something was pressed */
static int buttons(void) {
    static uint32_t down, again, since;
    const unsigned b = hw_buttons();
    pressed = b && b == held ? pressed + 1u : 0u;
    if (b != held) since = diag.heartbeat;
    held = b;
    if (!b) { fired = 0; return 0; }
    if (fired) {                                /* hold to keep the marker moving */
        const uint32_t t = diag.heartbeat;
        if (mode != M_MARK || fired != 2u || (b != 2u && b != 4u) || t - down < 400u || t - again < 50u) return 0;
        again = t;
        move((b == 2u ? -1 : 1) * (t - down > 1600u ? 3 : 1));
        return 1;
    }
    if (pressed < 2u || diag.heartbeat - since < (on ? 8u : 20u)) return 0;
    fired = 2; down = again = diag.heartbeat;
    for (unsigned k = 0; k < 4u; k++) if (b == 1u << k) { press(k); return 1; }
    return 0;
}

static void times(void) {                        /* where a sweep spends its time */
    static const char *const name[T_N] = {" tune ", " lock ", " read ", " draw "};
    char b[120], *p = put(b, "VNA TIME us a point:");
    if (!spent_n) { usb_send_text("VNA: no whole sweep yet\r\n"); return; }
    for (unsigned k = 0; k < T_N; k++) { p = put(p, name[k]); p = dec(p, spent[k] / spent_n); }
    p = put(p, ", sweep "); p = dec(p, sweep_ms); put(p, " ms\r\n");
    usb_send_text(b);
}
int vna_command(const char *s) {                    /* s starts after "VNA" */
    if (mode >= M_SIG) { mode = M_HOME; synth_rf_stop("SIGINT over"); home(); }
    if (same(s, ":DATA")) {
        if (!f1) usb_send_text("VNA: no sweep yet\r\n");
        else if (!data_row) { data_row = 1; data_kind = 0; t_data = diag.heartbeat; }
        return 1;
    }
    if (same(s, ":S2P")) {
        if (!f1) usb_send_text("VNA: no sweep yet\r\n");
        else if (!data_row) { data_row = 1; data_kind = 1; t_data = diag.heartbeat; }
        return 1;
    }
    if (same(s, ":THRU") || same(s, ":OPEN")) { usb_send_text("VNA: now done with VNA:CAL\r\n"); return 1; }
    if (same(s, ":RAW")) { cal_ok = 0; usb_send_text("VNA: corrections off. The saved calibration comes back at power-on\r\n"); live(); return 1; }
    if (same(s, ":VIEW")) { next_view(); return 1; }
    if (same(s, ":FAST") || same(s, ":FINE")) {
        fine = s[2] == 'I';
        usb_send_text(fine ? "VNA: fine from the next start\r\n" : "VNA: fast from the next start\r\n");
        if (mode == M_TOOLS) keys();
        return 1;
    }
    if (same(s, ":TIME")) { times(); return 1; }
    if (same(s, ":SETTLE")) { if (on) settle_row = 1; else usb_send_text("VNA: start the sweep first\r\n"); return 1; }
    if (same(s, ":CAL")) { cal_press(); return 1; }
    unsigned a = f1 ? f0 : F_MIN, b = f1 ? f1 : F_MAX;
    if (same(s, ":FULL")) { a = F_MIN; b = F_MAX; }
    else if (*s) {
        if (*s++ != ':' || !num(&s, &a) || *s++ != ':' || !num(&s, &b) || *s) return 0;
        if (a < F_MIN || b > F_MAX || b < a + SPAN_MIN) {
            usb_send_text("VNA: use 25 to 5950 MHz, at least 100 apart, like VNA:800:1000\r\n");
            return 1;
        }
    }
    cal_btn = 0;
    synth_rf_stop("new sweep");
    start(a, b);
    return 1;
}
static char *five(char *p, float a) {             /* -1.23456 */
    if (a < 0) { *p++ = '-'; a = -a; }
    if (a > 999.f) a = 999.f;
    unsigned n = (unsigned)(a * 100000.f + 0.5f), d = 10000u;
    p = dec(p, n / 100000u); *p++ = '.';
    for (n %= 100000u; d; d /= 10u) *p++ = (char)('0' + n / d % 10u);
    *p = 0;
    return p;
}
/* How long do the switches and the receiver need? One frequency, level every
 * 0.2 ms right after each change. The sweep starts over afterwards. */
static void settle(void) {
    static const struct { uint8_t from, to; const char *name; } way[4] = {
        {25, 17, "to reflection"}, {17, 24, "to RX port"}, {24, 25, "to reference"}, {25, 25, "after tuning"}};
    unsigned q[20];
    const unsigned w = settle_row - 1u;
    char b[180], *p;
    if (synth_vna_locked()) {
        rfsw_combo(way[w].from);
        hw_us(900); hw_us(900); hw_us(900); hw_us(900);
        if (w == 3u) {
            const unsigned f = mhz(pt), g = f + 100u <= F_MAX ? f + 100u : f - 100u;
            tune(g);
            hw_us(900); hw_us(900); hw_us(900);
            tune(f);
        } else rfsw_combo(way[w].to);
        adc_trace(PA6, q);
        p = put(b, "SETTLE "); p = dec(p, mhz(pt)); p = put(p, " MHz "); p = put(p, way[w].name); *p++ = ':';
        for (unsigned i = 0; i < 20u; i++) { *p++ = ' '; p = dec(p, q[i]); }
        put(p, "\r\n");
        usb_send_text(b);
    } else usb_send_text("SETTLE: not locked\r\n");
    settle_row = settle_row == 4u ? 0u : settle_row + 1u;
    phase = 0;                                   /* measure this point again */
}
static void data_poll(void) {
    if (!data_row || diag.heartbeat - t_data < 3u) return;
    t_data = diag.heartbeat;
    char b[120], *p;
    if (data_row > POINTS) {
        p = put(b, "VNA END sweeps "); p = dec(p, sweeps); p = put(p, " missed "); p = dec(p, bad_total);
        p = put(p, " slowest lock "); p = dec(p, worst_ms); p = put(p, " ms, tone off by "); p = dec(p, (unsigned)(rate < 0 ? -rate : rate) * 10u / 131u); put(p, rate < 0 ? " ppm low\r\n" : " ppm high\r\n");
        usb_send_text(b);
        data_row = 0;
        return;
    }
    const unsigned i = data_row++ - 1u;
    if (data_kind) {
        if (!i) usb_send_text(calibrated() ? "! calibrated\r\n# MHZ S RI R 50\r\n" : "! NOT calibrated\r\n# MHZ S RI R 50\r\n");
        if (!v[i][0]) return;
        const Cx g = s11(i), t = s21(i);
        p = dec(b, mhz(i)); *p++ = ' '; p = five(p, g.re); *p++ = ' '; p = five(p, g.im);
        *p++ = ' '; p = five(p, t.re); *p++ = ' '; p = five(p, t.im);
        put(p, " 0 0 0 0\r\n");
        usb_send_text(b);
        return;
    }
    p = put(b, "V "); p = dec(p, mhz(i));
    for (unsigned k = 0; k < 3u; k++) { *p++ = ' '; p = dec(p, v[i][k]); }
    for (unsigned k = 0; k < 2u; k++) { *p++ = ' '; p = degrees(p, ang[i][k]); }
    put(p, "\r\n");
    usb_send_text(b);
}
static void next(void) {
    phase = 0; tries = 0;
    if (pt + 1u < POINTS) { draw = ++pt; return; }      /* drawn while the next frequency settles */
    const uint32_t from = hw_cycles();
    plot();
    (void)lap(T_DRAW, from);
    spent_n += POINTS;
    sweep_ms = (hw_cycles() - spent_all) / 64000u;
    spent_all = hw_cycles();
    pt = 0; prev_x = -1; sweeps++;
    const int was = marker();
    const unsigned low = best();
    mk_auto = low < POINTS ? (int)low : -1;
    marker_moved(was);
    cal_sweep();
    if (sweeps == 1u) {
        char b[64], *p = put(b, "VNA one sweep takes "); p = dec(p, (hw_cycles() - t_sweep) / 64000u); put(p, " ms\r\n");
        usb_send_text(b);
    }
}
void vna_poll(void) {
    static unsigned loaded;
    if (!loaded) {
        uint32_t a, b;
        loaded = 1;
        if (store_load((uint32_t *)(void *)&kept, sizeof kept / 4u, &a, &b) && a >= F_MIN && b <= F_MAX && a + SPAN_MIN <= b) {
            cal_ok = 1; cal0 = a; cal1 = b;
            usb_send_text("VNA: saved calibration loaded\r\n");
        }
    }
    const int st = store_poll();
    if (st == 2) usb_send_text("VNA CAL saved, it stays after power-off\r\n");
    if (st == 3) usb_send_text("VNA CAL could not be saved. Kept until power-off\r\n");
    data_poll();
    if (screen_is_pins() && !synth_busy()) {    /* pin finder: hold the bottom button to leave */
        if (diag.heartbeat == t0) return;
        t0 = diag.heartbeat;
        pressed = hw_buttons() == 8u ? pressed + 1u : 0u;
        if (pressed >= 800u) { pressed = 0; screen_pins_page(0); }
        return;
    }
    if (!screen_is_vna() || !f1) return;
    if (!on) {
        if (synth_busy() || diag.heartbeat == t0) return;       /* once a ms */
        t0 = diag.heartbeat;
    }
    if (buttons()) return;
    if (!on) return;
    if (mode >= M_SIG) { sg_poll(); return; }
    if (settle_row && phase == 2u) { settle(); return; }
    if (phase == 0u) {                              /* new frequency, chips mute until locked */
        uint32_t at = hw_cycles();
        const unsigned f = mhz(pt);
        rfsw_combo(path[0]);
        tune(f);
        const uint32_t set = at = lap(T_TUNE, at);
        t0 = diag.heartbeat;
        if (draw) {
            const unsigned now = pt;
            pt = draw - 1u; draw = 0;
            plot();
            pt = now;
            at = lap(T_DRAW, at);
        }
        const uint32_t gone = (hw_cycles() - set) / 64u;
        if (gone < 300u) hw_us(300u - gone);
        (void)lap(T_LOCK, at);
        phase = 1;
        return;
    }
    if (phase == 1u) {
        if (synth_vna_locked()) {
            const unsigned ms = diag.heartbeat - t0;
            if (ms > worst_ms) worst_ms = ms;
            missed = 0; phase = 2;
            hw_us(fine ? 400 : 100);
            /* The RX port is not shown as SWR or Smith chart. There it is read
             * at one point in eight, so that the numbers and the data stay fresh. */
            brief = view && sweeps && !cal_step && !data_row && (pt + sweeps) % 8u && marker() != (int)pt;
            return;
        }
        if (diag.heartbeat - t0 < 15u) return;
        if (++tries < 3u) { phase = 0; return; }
        v[pt][0] = 0; bad_total++;                  /* a gap in the picture */
        if (++missed == 5u) { synth_rf_stop("5 points in a row did not lock"); return; }
        next();
        return;
    }
    unsigned all, dc;
    const unsigned k = phase - 2u;
    const uint32_t at = hw_cycles();
    if (k) rfsw_combo(path[k]);
    hw_us(fine ? 1000 : 250);
    if (!k && !have_rate) first_rate();
    adc_read(PA6, k < 3u ? &v[pt][k] : &ref1, &all, &dc);
    p_at[k] = adc_phase(&t_at[k]);
    (void)lap(T_READ, at);
    if (++phase == 4u && brief) phase = 5;
    if (phase < 6u) return;
    v[pt][0] = (v[pt][0] + ref1 + 1u) / 2u;
    if (v[pt][0] < 20u) v[pt][0] = 0;               /* reference under 2 counts: no reading */
    angles();
    if (!brief) rx_with[pt] = raw(pt, 0);
    next();
}
