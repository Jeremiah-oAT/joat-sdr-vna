/* The measuring engine: one frequency at a time. GPL-3.0-or-later.
 *
 * U4 output A sends, U9 output A runs 45 MHz above it, U7 gives the second
 * mixer 45.005 MHz, and PA6 gets a 5 kHz tone. Paths found on JoAT's bench,
 * 2026-12-28. Readings per point: reference, reflection, RX port if wanted,
 * reference. The menus and charts are in ui.c.
 * JoAT approved 25 to 5950 MHz at the lowest power, running until stopped.
 *
 * Phase: the converter runs on the STM32's own oscillator, up to 1 % off the
 * 24 MHz that makes the tone. So the reference is read before and after the
 * other two, and the tone's own advance between the two gives the exact rate.
 */
#include <stdint.h>
#include "vna.h"
#include "ui.h"
#include "hw.h"
#include "synth.h"
#include "screen.h"
#include "fmc.h"
#include "rfsw.h"
#include "adc.h"
#include "usb.h"
#define PA6 4u                      /* index in adc.c */
#ifdef HOST
unsigned hw_buttons(void);
static void buttons_init(int up) { (void)up; }
#else
#define R32(a) (*(volatile uint32_t *)(uintptr_t)(a))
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
static uint16_t ang[2];                        /* against the reference, 65536 = one turn */
static unsigned p_at[4], have_rate, brief;     /* brief: without the RX port */
static uint32_t t_at[4];
static int rate;                               /* tone error in 1/262144 turn per 10 ms */
static unsigned on, was_fine, worst_ms, bad_total;      /* on: 1 sweep, 2 receive only */
static int closing;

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
        ang[k] = (uint16_t)(extra(0, k + 1u) - part);
    }
}
static float sine(unsigned a) {                 /* 65536 = one turn */
    int t = (int)(a & 65535u);
    if (t > 49152) t -= 65536;
    else if (t > 16384) t = 32768 - t;
    const float x = (float)t * 9.58737992e-5f, q = x * x;
    return x * (1.f - q / 6.f * (1.f - q / 20.f * (1.f - q / 42.f * (1.f - q / 72.f))));
}
/* ---- open, close --------------------------------------------------------- */
int vna_open(int receive) {
    if (on == (receive ? 2u : 1u)) return 1;
    vna_close("");
    if (synth_busy()) { usb_send_text("VNA: busy\r\n"); return 0; }
    buttons_init(1);
    screen_sample_init();
    rfsw_default();
    rfsw_save();
    const int e = adc_begin(1), c = clk_if(7, 1);
    if (e || c != 1 || !synth_vna_open()) {
        usb_send_text(e ? "VNA: converter failed\r\n" : "VNA: clock chip failed\r\n");
        adc_end(); (void)clk_if(7, 0); rfsw_restore();
        return 0;
    }
    if (receive) { synth_lo_open(); rfsw_combo(24); }
    was_fine = 9; have_rate = 0;
    on = receive ? 2 : 1;
    return 1;
}
void vna_close(const char *why) {
    if (!on) return;
    closing = 1;
    synth_rf_stop(why);
    closing = 0;
}
int vna_is_open(void) { return (int)on; }
void vna_closed(const char *why) {              /* from synth.c: the outputs were just switched off */
    (void)why;
    on = 0;
    adc_end();
    adc_length(500);
    rfsw_restore();
    if (clk_if(7, 0) < 0) usb_send_text("CLK ERR: off not confirmed, power off to be sure\r\n");
    if (!closing) ui_stopped();
}
unsigned vna_worst_lock(unsigned *missed) { *missed = bad_total; return worst_ms; }

/* ---- one point ----------------------------------------------------------- */
/* At 45, 90 and some other multiples of 5 MHz the sender's harmonics land on the
 * 45 MHz inside the receiver, so go 62 kHz beside. */
static uint32_t beside(uint32_t khz) {
    const uint32_t m = (khz + 2500u) / 5000u * 5000u;
    return khz < 200000u && khz + 62u > m && khz < m + 62u ? m + 62u : khz;
}
static Cx ratio(unsigned v, unsigned ref, unsigned a) {
    const float r = (float)v / (float)ref;
    Cx z;
    z.re = r * sine(a + 16384u); z.im = r * sine(a);
    return z;
}
/* Fast: 1 ms a reading after 0.25 ms for the switches, 0.65 ms after tuning.
 * Measured on 2026-12-30 at 274, 1086, 1347 and 1927 MHz: steady after 0.2 and
 * 0.4 ms. Fine: 2 ms after 1 ms. About 5 ms a point, 7 ms with the RX port. */
int vna_point(uint32_t khz, int rx, int fine, Cx *back, Cx *thru) {
    unsigned v[4], all, dc;
    if (on != 1u) return 1;
    if (was_fine != (unsigned)fine) { was_fine = (unsigned)fine; adc_length(fine ? 200 : 100); }
    brief = !rx;
    for (unsigned tries = 0;; tries++) {
        if (tries == 3u) { bad_total++; return 1; }
        rfsw_combo(path[0]);
        synth_tune(beside(khz));
        const uint32_t t0 = hw_cycles();
        hw_us(300);
        while (!synth_vna_locked() && hw_cycles() - t0 < 15u * 64000u) { tick(); hw_us(20); }
        const unsigned ms = (hw_cycles() - t0) / 64000u;
        if (ms >= 15u) continue;
        if (ms > worst_ms) worst_ms = ms;
        break;
    }
    hw_us(fine ? 400 : 100);
    for (unsigned k = 0; k < 4u; k++) {
        if (k == 2u && !rx) continue;
        if (k) rfsw_combo(path[k]);
        hw_us(fine ? 1000 : 250);
        if (!k && !have_rate) first_rate();
        adc_read(PA6, &v[k], &all, &dc);
        p_at[k] = adc_phase(&t_at[k]);
    }
    const unsigned ref = (v[0] + v[3] + 1u) / 2u;
    if (ref < 20u) { bad_total++; return 2; }       /* reference under 2 counts: no reading */
    angles();
    *back = ratio(v[1], ref, ang[0]);
    if (rx) *thru = ratio(v[2], ref, ang[1]);
    return 0;
}

/* ---- buttons: BACK, LEFT, OK, RIGHT from top to bottom ------------------- */
static void buttons(void) {
    static uint32_t seen, since, down, again;
    static unsigned held, up;                       /* up: all released since the last press. One held since power-on does not count */
    static const uint8_t ev[4] = {EV_BACK, EV_LEFT, EV_OK, EV_RIGHT};
    const uint32_t t = diag.heartbeat;
    if (t == seen) return;                          /* once a ms */
    seen = t;
    const unsigned b = hw_buttons();
    if (b != held) { held = b; since = t; return; }
    if (!b) { up = 1; return; }
    if (t - since < 15u) return;
    if (up) {
        up = 0; down = again = t;
        for (unsigned k = 0; k < 4u; k++) if (b == 1u << k) ui_event(ev[k]);
        return;
    }
    if ((b == 2u || b == 8u) && down && t - down >= 450u && t - again >= (t - down > 2000u ? 60u : 140u)) {
        again = t;                                  /* LEFT and RIGHT repeat while held */
        ui_event(b == 2u ? EV_LEFT : EV_RIGHT);
    }
}
void vna_home(void) { buttons_init(1); ui_start(); }        /* the panel has just been set up */

void vna_poll(void) {
    static uint32_t t0;
    static unsigned pressed;
    if (screen_is_pins() && !synth_busy()) {    /* pin finder: hold the bottom button to leave */
        if (diag.heartbeat == t0) return;
        t0 = diag.heartbeat;
        pressed = hw_buttons() == 8u ? pressed + 1u : 0u;
        if (pressed >= 800u) { pressed = 0; screen_pins_page(0); }
        return;
    }
    if (!screen_is_vna()) { if (on) vna_close("screen"); return; }
    buttons();
    ui_step();
}
#ifndef HOST                                    /* the compiler calls these; there is no C library */
void __aeabi_memcpy(void *to, const void *from, unsigned n) { volatile uint8_t *a = to; const uint8_t *b = from; while (n--) *a++ = *b++; }
void __aeabi_memcpy4(void *to, const void *from, unsigned n) { __aeabi_memcpy(to, from, n); }
void __aeabi_memclr(void *to, unsigned n) { volatile uint8_t *a = to; while (n--) *a++ = 0; }
void __aeabi_memclr4(void *to, unsigned n) { __aeabi_memclr(to, n); }
#endif
