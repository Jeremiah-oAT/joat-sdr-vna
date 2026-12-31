/* JoAT VNA6 start page and pin finder, GPL-3.0-or-later.
 * Font and text drawing from JoAT SDR for the NanoVNA-F V3 (gfx.c).
 *
 * Pin finder: twice per pass each unassigned pin gets a weak pull-down, then
 * a weak pull-up, for 40 us, and is read. It is never a strong output.
 *   HI held high outside the MCU   LO held low   -- nothing holding it
 * A pressed button or the touch pen line shows up as a change.
 */
#include <stdint.h>
#include "screen.h"
#include "fmc.h"
#include "usb.h"
#include "synth.h"
#include "rfsw.h"
#include "vna.h"
#include "gfx.h"
#define NPORT 6u                 /* A-E, then H */

/* ---- pin sampling ----------------------------------------------------- */
/* PC10 and PC0 change by themselves, so they are not watched. Excluded: touch PB3-6 and PD6 (handled below), USB PA11/12, SWD PA13/14, synthesizers PE2-6,
 * I2C PB0/1 and PB8/9, all LCD pins.
 * PC14/15, PD7 and PH0/1 added in v0.3.28. */
static const uint16_t watch[NPORT] = {0x87FFu, 0xFC84u, 0xFBFEu, 0x1084u, 0x0003u, 0x0003u};

#ifdef HOST
void sample_port(unsigned n, uint16_t mask, uint16_t *dn, uint16_t *up);
static void sample_init(void) {}
void touch_init(void);
int touch_pen(void);
int touch_xy(int *a, int *b);
#else
#define R32(a) (*(volatile uint32_t *)(uintptr_t)(a))
static void sample_init(void) {
    R32(0x580244E0u) |= 0x9Fu;          /* GPIOA-E and H clocks */
    (void)R32(0x580244E0u);
    R32(0xE000EDFCu) |= 1u << 24;       /* cycle counter */
    R32(0xE0001FB0u) = 0xC5ACCE55u;
    R32(0xE0001000u) |= 1u;
}
static void wait40(void) {
    __asm__ volatile ("dsb sy" ::: "memory");
    uint32_t t = R32(0xE0001004u);
    while (R32(0xE0001004u) - t < 2560u) (void)0;
}
static void sample_port(unsigned n, uint16_t mask, uint16_t *dn, uint16_t *up) {
    const uint32_t port = 0x58020000u + 0x400u * (n == 5u ? 7u : n);
    uint32_t two = 0;
    for (unsigned i = 0; i < 16u; i++) if (mask & (1u << i)) two |= 3u << (2u * i);
    const uint32_t mode = R32(port), pull = R32(port + 12u);
    R32(port + 12u) = (pull & ~two) | (two & 0xAAAAAAAAu);
    R32(port) = mode & ~two;
    wait40();
    *dn = (uint16_t)R32(port + 16u) & mask;
    R32(port + 12u) = (pull & ~two) | (two & 0x55555555u);
    wait40();
    *up = (uint16_t)R32(port + 16u) & mask;
    R32(port) = mode;
    R32(port + 12u) = pull;
}
/* ---- XPT2046 touch ----------------------------------------------------- */
/* PB3 clock, PB4 data out, PB5 data in, PB6 pen (low = touched), PD6 select.
 * Confirmed on the bench in v0.3.27. The check still runs with weak pulls at
 * every start, and the lines become outputs only if it passes. */
#define GB 0x58020400u
#define GD 0x58020C00u
static unsigned driven;
static void weak(uint32_t port, unsigned pin, unsigned high) {
    R32(port + 24u) = 1u << (high ? pin : pin + 16u);   /* used once driven */
    R32(port + 12u) = (R32(port + 12u) & ~(3u << (2u * pin))) | ((high ? 1u : 2u) << (2u * pin));
}
static unsigned level(uint32_t port, unsigned pin) { return (R32(port + 16u) >> pin) & 1u; }
static void half(void) {                /* 5 us weak, 1 us driven */
    __asm__ volatile ("dsb sy" ::: "memory");
    uint32_t t = R32(0xE0001004u);
    while (R32(0xE0001004u) - t < (driven ? 64u : 320u)) (void)0;
}
static unsigned conv(unsigned cmd) {    /* one 24-clock conversion */
    unsigned v = 0;
    for (unsigned i = 0; i < 24u; i++) {
        weak(GB, 5, i < 8u ? (cmd >> (7u - i)) & 1u : 0u);
        half();
        weak(GB, 3, 1); half();
        weak(GB, 3, 0);
        /* output changes on the falling edge; result is clocks 9-20 */
        half();
        if (i >= 8u && i < 20u) v = (v << 1) | level(GB, 4);
    }
    return v;
}
static void touch_init(void) {
    char b[80], *p = b;
    unsigned seen = 0;
    driven = 0;
    static const char head[] = "TOUCH CHECK data line, select high/low: ";
    weak(GD, 6, 1); weak(GB, 3, 0); weak(GB, 5, 0); weak(GB, 6, 1);
    R32(GB) &= ~((3u << 6) | (3u << 8) | (3u << 10) | (3u << 12));
    R32(GD) &= ~(3u << 12);
    wait40();
    weak(GD, 6, 0); wait40(); (void)conv(0x90); weak(GD, 6, 1); wait40();
    for (unsigned i = 0; head[i]; i++) *p++ = head[i];
    for (unsigned s = 2; s--; ) {       /* select high, then low */
        weak(GD, 6, s); wait40();
        weak(GB, 4, 0); wait40(); seen = (seen << 1) | level(GB, 4); *p++ = (char)('0' + (seen & 1u));
        weak(GB, 4, 1); wait40(); seen = (seen << 1) | level(GB, 4); *p++ = (char)('0' + (seen & 1u));
        *p++ = ' ';
    }
    weak(GD, 6, 1); weak(GB, 4, 0);
    if (seen == 4u) {                   /* 01 00: select controls the data line */
        R32(GB) |= (1u << 6) | (1u << 10);
        R32(GD) |= 1u << 12;
        driven = 1;
        *p++ = 'O'; *p++ = 'K';
    }
    *p++ = '\r'; *p++ = '\n'; *p = 0;
    usb_send_text(b);                   /* expect 01 00 */
}
static int touch_pen(void) { return !level(GB, 6); }
static int mid(int *v) {                /* median of 5 */
    for (int i = 1; i < 5; i++) for (int j = i; j > 0 && v[j] < v[j - 1]; j--) { int q = v[j]; v[j] = v[j - 1]; v[j - 1] = q; }
    return v[2];
}
/* 1 = steady reading, 0 = the five samples disagree */
static int touch_xy(int *a, int *b) {
    int va[5], vb[5];
    weak(GD, 6, 0); half();
    (void)conv(0xD0);
    for (int i = 0; i < 5; i++) { va[i] = (int)conv(0xD0); vb[i] = (int)conv(0x90); }
    weak(GD, 6, 1); half(); half();
    *a = mid(va); *b = mid(vb);         /* mid() leaves them sorted */
    return va[4] - va[0] < 120 && vb[4] - vb[0] < 120;
}
#endif

enum { S_LO, S_FLOAT, S_ODD, S_HI };
static const char *const sname[4] = {"LO", "--", "??", "HI"};
static uint8_t now[NPORT][16], cand[NPORT][16], count[NPORT][16], hits[NPORT][16];
static unsigned page, scan_port, passes, want_pins;
static uint32_t timer;
static const uint8_t rotations[4] = {0x60, 0xA0, 0x20, 0xE0};
static unsigned rot;
#define BOXES 4u
static uint8_t box_pin[BOXES], box_idle[BOXES];
static unsigned nbox;
/* touch */
static const short target[4][2] = {{40, 40}, {760, 40}, {760, 440}, {40, 440}};
static int raw[4][2], cal_swap, cx0, cxd, cy0, cyd, last_x, last_y, try_x, try_y;
static unsigned cal_ok, cal_step, pen_ms, pen_used, touch_div;

static char *put(char *p, const char *s) { while (*s) *p++ = *s++; *p = 0; return p; }
static char *pinname(char *p, unsigned n, unsigned i) {
    *p++ = 'P'; *p++ = "ABCDEH"[n];
    if (i >= 10u) *p++ = '1';
    *p++ = (char)('0' + i % 10u);
    *p = 0;
    return p;
}
static char *num(char *p, int v) {
    char q[12]; int n = 0;
    if (v < 0) { *p++ = '-'; v = -v; }
    do { q[n++] = (char)('0' + v % 10); v /= 10; } while (v);
    while (n) *p++ = q[--n];
    *p = 0;
    return p;
}
static void draw_box(unsigned k) {
    unsigned n = box_pin[k] >> 4, i = box_pin[k] & 15u, s = now[n][i];
    int x = 88 + (int)(k % 4u) * 160, y = 158 + (int)(k / 4u) * 66;
    uint16_t c = s != box_idle[k] ? GREEN : GREY;
    char b[16], *p;
    fill(x, y, 144, 56, c);
    fill(x + 3, y + 3, 138, 50, BLACK);
    pinname(b, n, i); text(x + 12, y + 8, b, 3, s != box_idle[k] ? GREEN : WHITE);
    p = put(b, sname[box_idle[k]]); p = put(p, "  X"); num(p, hits[n][i]);
    text(x + 12, y + 34, b, 2, GREY);
}
static char last[24];
static void draw_last(void);
static void changed(unsigned n, unsigned i, unsigned from, unsigned to) {
    char b[48], *p;
    unsigned k = 0, id = (n << 4) | i;
    while (k < nbox && box_pin[k] != id) k++;
    if (k == nbox && nbox < BOXES) { box_pin[k] = (uint8_t)id; box_idle[k] = (uint8_t)from; nbox++; }
    if (hits[n][i] >= 40u) return;
    if (k < nbox && to == box_idle[k]) { draw_box(k); return; }   /* released */
    if (++hits[n][i] == 40u) {          /* a busy signal, not a button */
        p = put(b, "PIN "); p = pinname(p, n, i); put(p, " is busy, muted\r\n");
        usb_send_text(b);
        return;
    }
    p = put(b, "PIN "); p = pinname(p, n, i); *p++ = ' ';
    p = put(p, sname[from]); p = put(p, " > "); p = put(p, sname[to]); put(p, "\r\n");
    usb_send_text(b);
    if (k < nbox) draw_box(k);
    p = pinname(last, n, i); *p++ = ' '; put(p, to == S_LO ? "LOW" : to == S_HI ? "HIGH" : "CHANGED");
    draw_last();
}
static void scan(unsigned n) {
    uint16_t dn, up;
    const uint16_t w = watch[n] & (uint16_t)~rfsw_held(n);   /* leave driven switch lines alone */
    sample_port(n, w, &dn, &up);
    for (unsigned i = 0; i < 16u; i++) {
        if (!(w & (1u << i))) continue;
        uint8_t s = (uint8_t)((((dn >> i) & 1u) << 1) | ((up >> i) & 1u));
        if (s != cand[n][i]) { cand[n][i] = s; count[n][i] = 0; continue; }
        if (count[n][i] < 2u) { count[n][i]++; continue; }
        if (s == now[n][i]) continue;
        unsigned from = now[n][i];
        now[n][i] = s;
        if (passes > 60u) changed(n, i, from, s);
    }
}

/* ---- touch: four targets, then draw ------------------------------------ */
static int iabs(int v) { return v < 0 ? -v : v; }
static void cross(unsigned k, uint16_t c) {
    int x = target[k][0], y = target[k][1];
    fill(x - 18, y - 1, 37, 3, c); fill(x - 1, y - 18, 3, 37, c);
}
static void status(const char *s, uint16_t c) {
    fill(88, 358, 420, 16, BLACK);
    text(88, 358, s, 2, c);
}
static void show_raw(int a, int b) {
    char s[32], *p = put(s, "RAW "); p = num(p, a); p = put(p, " , "); num(p, b);
    fill(520, 358, 250, 16, BLACK);
    text(520, 358, s, 2, GREY);
}
static int calibrate(void) {
    int s = iabs(raw[1][1] - raw[0][1]) > iabs(raw[1][0] - raw[0][0]), u = s ? 1 : 0, v = 1 - u;
    int xa = (raw[0][u] + raw[3][u]) / 2, xb = (raw[1][u] + raw[2][u]) / 2;
    int ya = (raw[0][v] + raw[1][v]) / 2, yb = (raw[2][v] + raw[3][v]) / 2;
    if (iabs(xb - xa) < 800 || iabs(yb - ya) < 800) return 0;
    /* opposite corners must agree, or one tap missed */
    if (iabs(raw[0][u] - raw[3][u]) > 400 || iabs(raw[1][u] - raw[2][u]) > 400 ||
        iabs(raw[0][v] - raw[1][v]) > 400 || iabs(raw[2][v] - raw[3][v]) > 400) return 0;
    cal_swap = s; cx0 = xa; cxd = xb - xa; cy0 = ya; cyd = yb - ya;
    return 1;
}
static void touch_step(void) {
    int a, b;
    if (!touch_pen()) { pen_ms = 0; pen_used = 0; try_x = -1000; return; }
    if (++pen_ms < (cal_step < 4u ? 20u : 5u)) return;
    if (!touch_xy(&a, &b) || !touch_pen()) return;   /* unsteady or lifted */
    if (cal_step < 4u) {
        if (pen_used) return;           /* one reading per tap */
        pen_used = 1;
        show_raw(a, b);
        char s[48], *p = put(s, "TOUCH target "); p = num(p, (int)cal_step + 1);
        p = put(p, " raw "); p = num(p, a); *p++ = ' '; p = num(p, b); put(p, "\r\n");
        usb_send_text(s);
        raw[cal_step][0] = a; raw[cal_step][1] = b;
        cross(cal_step, BLACK);
        if (++cal_step < 4u) { cross(cal_step, WHITE); return; }
        if (!calibrate()) {
            cal_step = 0; cross(0, WHITE);
            status("READINGS DO NOT FIT, TRY AGAIN", AMBER);
            usb_send_text("TOUCH CAL failed\r\n");
            return;
        }
        p = put(s, "TOUCH CAL ok "); p = num(p, cal_swap); *p++ = ' ';
        p = num(p, cx0); *p++ = ' '; p = num(p, cxd); *p++ = ' ';
        p = num(p, cy0); *p++ = ' '; p = num(p, cyd); put(p, "\r\n");
        usb_send_text(s);
        cal_ok = 1;
        status("TOUCH WORKS! DRAW ON THE SCREEN", GREEN);
        return;
    }
    if (pen_used == 1u) return;         /* still holding the last target */
    int x = 40 + ((cal_swap ? b : a) - cx0) * 720 / cxd;
    int y = 40 + ((cal_swap ? a : b) - cy0) * 400 / cyd;
    /* a point counts only if the next reading lands near it */
    int near = iabs(x - try_x) < 60 && iabs(y - try_y) < 60;
    try_x = x; try_y = y;
    if (!near) return;
    int dx = x - last_x, dy = y - last_y, n = iabs(dx) > iabs(dy) ? iabs(dx) : iabs(dy);
    if (!pen_used) { n = 0; dx = dy = 0; last_x = x; last_y = y; }   /* new stroke */
    n = n / 3 + 1;
    for (int i = 1; i <= n; i++) fill(last_x + dx * i / n - 2, last_y + dy * i / n - 2, 5, 5, CYAN);
    last_x = x; last_y = y;
    pen_used = 2;
}

/* ---- clock test line --------------------------------------------------- */
static void draw_last(void) {
    fill(88, 226, 624, 64, BLACK);
    text(88, 234, last[0] ? last : "NOTHING YET", 6, last[0] ? GREEN : GREY);
}
static unsigned clk_state[2];            /* U11, U7 */
static void draw_clock(void) {
    static const char *const msg[4] = {"OFF", "ERROR, SEE TERMINAL", "ON, NOT LOCKED", "10 MHZ, LOCKED"};
    for (unsigned k = 0; k < 2u; k++) {
        unsigned s = clk_state[k];
        int y = 386 + (int)k * 28;
        fill(212, y, 480, 24, BLACK);
        text(212, y, k ? "U7" : "U11", 3, WHITE);
        text(284, y, msg[s], 3, s == 3u ? GREEN : s ? AMBER : GREY);
    }
}
/* ---- synthesizer lines -------------------------------------------------- */
static void screen_synth_lines(void) {
    static const char *const msg[6] = {"ASLEEP", "NO REPLY SEEN", "ANSWERS", "TESTING...", "LOCKS, NOW ASLEEP", "ON AIR 915 MHZ"};
    for (unsigned k = 0; k < 2u; k++) {
        unsigned s = (unsigned)synth_state(k ? 9 : 4);
        int y = 298 + (int)k * 28;
        fill(212, y, 480, 24, BLACK);
        text(212, y, k ? "U9" : "U4", 3, WHITE);
        text(284, y, msg[s], 3, s == 2u || s == 4u ? GREEN : s == 5u ? RED : s == 1u ? AMBER : GREY);
    }
}
/* ---- start page ------------------------------------------------------- */
static void draw_page(void) {
    fill(0, 0, LCD_W, LCD_H, BLACK);
    text(166, 16, "JOAT SDR VNA6", 6, WHITE);
    text(244, 70, "J0AT.COM   V0.3.54 TEST", 2, CYAN);
    text(88, 104, "PIN FINDER", 3, AMBER);
    text(88, 134, "TOUCH A PART THROUGH 1K TO GROUND OR 3.3V", 2, WHITE);
    text(88, 298, "SYNTH", 3, AMBER);
    screen_synth_lines();
    nbox = 0; last[0] = 0;              /* fresh start on every LCD:HOME */
    for (unsigned n = 0; n < NPORT; n++) for (unsigned i = 0; i < 16u; i++) if (hits[n][i] < 40u) hits[n][i] = 0;   /* muted stays muted */
    draw_last();
    text(88, 386, "CLOCK", 3, AMBER);
    text(28, 452, "HOLD THE BOTTOM BUTTON FOR 1 SECOND TO GO BACK", 2, WHITE);
    draw_clock();
    pen_ms = 0; pen_used = 1;
    if (cal_ok) {
        cal_step = 4;
        status("TOUCH READY", GREEN);
    } else {
        cal_step = 0;
        status("TAP THE CENTER OF EACH CROSS", WHITE);
        cross(0, WHITE);
    }
}

void screen_home(void) { want_pins = 0; page = 1; }
void screen_touch_cal(void) { cal_ok = 0; want_pins = 1; page = 1; }
void screen_clock(int on, int which) {
    unsigned k = which == 7;
    clk_state[k] = on ? (unsigned)(clk_test(which) + 2) : clk_off(which) ? 1u : 0u;
    if (page == 3u) draw_clock();
}
void screen_clocks_off(void) { clk_state[0] = clk_state[1] = 0; if (page == 3u) draw_clock(); }
void screen_synth(void) { if (page == 3u) screen_synth_lines(); }
void screen_note(const char *s) {
    unsigned i = 0;
    for (; s[i] && i + 1u < sizeof last; i++) last[i] = s[i];
    last[i] = 0;
    if (page == 3u) draw_last();
}
int screen_take(void) {                  /* page 5: the sweep; LCD:HOME leaves it */
    if ((page != 3u && page != 5u) || !lcd_page_ready()) return 0;
    page = 5;
    return 1;
}
int screen_is_pins(void) { return page == 3u; }
void screen_pins_page(int on) { want_pins = (unsigned)on; page = page == 3u || page == 5u ? 2u : 1u; }
int screen_is_vna(void) { return page == 5u; }
void screen_fill(int x, int y, int w, int h, uint16_t c) { if (page == 5u) fill(x, y, w, h, c); }
void screen_text(int x, int y, const char *t, int s, uint16_t c) { if (page == 5u) text(x, y, t, s, c); }
void screen_sample_init(void) { sample_init(); }
uint16_t screen_sample(unsigned port, uint16_t *dn, uint16_t *up) {
    const uint16_t w = watch[port] & (uint16_t)~rfsw_held(port);
    sample_port(port, w, dn, up);
    return w;
}
void screen_dfu(int rom) {
    synth_rf_stop("restarting");
    if (!synth_busy()) synth_quiet();
    if (clk_state[0]) (void)clk_off(11);
    if (clk_state[1]) (void)clk_off(7);
    if (page != 3u && page != 5u) return;
    page = 4;
    fill(0, 0, LCD_W, LCD_H, BLACK);
    text(148, 120, "USB UPDATE", 8, AMBER);
    if (!rom) { text(148, 240, "RESTARTING...", 3, WHITE); return; }
    text(130, 240, "OPEN STM32CUBEPROGRAMMER, PICK USB", 2, WHITE);
    text(130, 270, "WRITE THE .BIN AT 0X08000000", 2, WHITE);
    text(130, 330, "TO CANCEL, POWER OFF AND ON", 2, GREY);
}
void screen_rotate(void) {
    rot = (rot + 1u) & 3u;
    char b[24], *p = put(b, "ROTATION ");
    *p++ = (char)('1' + rot); put(p, " OF 4\r\n");
    usb_send_text(b);
    if (page == 3u || page == 5u) page = 2;
}
void screen_pins(void) {
    char b[100];
    for (unsigned n = 0; n < NPORT; n++) {
        char *p = put(b, "PINS P"); *p++ = "ABCDEH"[n]; p = put(p, " 0-15:");
        for (unsigned i = 0; i < 16u; i++) {
            *p++ = ' ';
            p = put(p, (watch[n] & (1u << i)) ? sname[now[n][i]] : "..");
        }
        put(p, "\r\n");
        usb_send_text(b);
    }
}

void screen_poll(void) {
    switch (page) {
    case 0:                              /* automatic start, once */
        if (diag.heartbeat < 200u) return;
        /* JoAT's unit, 2026-12-27; TOUCH:CAL measures again until power-off */
        cal_ok = 1; cal_swap = 1; cx0 = 3789; cxd = -3510; cy0 = 3553; cyd = -3137;
        page = 1;
        break;
    case 1:
        if (!lcd_start_page()) return;   /* busy with another LCD job */
        page = 2;
        break;
    case 2:
        if (lcd_failed()) { page = 4; return; }
        if (!lcd_page_ready()) return;
        lcd_reg(0x36); lcd_val(rotations[rot]);
        sample_init();
        touch_init();
        if (!want_pins) {
            page = 5;
            vna_home();
            lcd_reg(0x29);
            break;
        }
        draw_page();
        lcd_reg(0x29);
        passes = 0; scan_port = 0;
        timer = diag.heartbeat;
        page = 3;
        break;
    case 3:                              /* one port per ms, 5 ms a pass */
        if (!lcd_page_ready()) { page = 4; return; }   /* colour bars took over */
        if (diag.heartbeat == timer) return;
        timer = diag.heartbeat;
        if (synth_busy()) return;        /* the test samples the pins itself */
        scan(scan_port);
        if (++scan_port >= NPORT) { scan_port = 0; if (passes < 1000u) passes++; }
        if (++touch_div >= 2u) { touch_div = 0; if (passes > 60u) touch_step(); }
        break;
    default:                             /* idle until LCD:HOME */
        break;
    }
}
