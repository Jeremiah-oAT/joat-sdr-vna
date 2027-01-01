/* MAX2871 synthesizers U4 and U9: link test, lock test, RF test. GPL-3.0-or-later.
 *
 * Pins traced by JoAT:  U4 clock PE4, data PE3, latch PE2
 *                       U9 clock PE5, data PE3, latch PE6
 * The chip has two status outputs, LD and MUX, that can be ordered high or
 * low. The test alternates them and looks for STM32 pins that follow, which
 * proves the wiring and finds the return lines without driving anything new.
 * Return lines found in v0.3.34: U4 MUX = PC5, U9 MUX = PB7. LD drives an LED.
 * Register fields: MAX2871 data sheet. The RF output enables are 0
 * except during synth_rf(), added in v0.3.37 on JoAT's go-ahead.
 */
#include <stdint.h>
#include "synth.h"
#include "screen.h"
#include "usb.h"
#include "fmc.h"
#include "rfsw.h"
#include "adc.h"
#include "vna.h"
#define NPORT 6u
#define STEPS 8u             /* high/low alternations per signal */

#ifdef HOST
void pe_write(unsigned pin, unsigned v);
unsigned pin_read(unsigned port, unsigned pin);
static void pins_out(void) {}
static void pause_us(void) {}
static void pause_short(void) {}
static uint32_t cycles(void) { return diag.heartbeat * 64000u; }
unsigned edges(unsigned c);
#else
#define R32(a) (*(volatile uint32_t *)(uintptr_t)(a))
#define GE 0x58021000u
static void pe_write(unsigned pin, unsigned v) { R32(GE + 24u) = 1u << (v ? pin : pin + 16u); }
static void pause_us(void) {
    __asm__ volatile ("dsb sy" ::: "memory");
    uint32_t t = R32(0xE0001004u);
    while (R32(0xE0001004u) - t < 64u) (void)0;
}
static void pause_short(void) {                  /* a quarter of a us */
    __asm__ volatile ("dsb sy" ::: "memory");
    uint32_t t = R32(0xE0001004u);
    while (R32(0xE0001004u) - t < 16u) (void)0;
}
static uint32_t cycles(void) { return R32(0xE0001004u); }
static void pins_out(void) {
    uint32_t m;
    R32(0x580244E0u) |= 1u << 4;
    (void)R32(0x580244E0u);
    for (unsigned p = 2; p <= 6u; p++) pe_write(p, 0);
    m = R32(GE + 4u) & ~0x7Cu; R32(GE + 4u) = m;            /* push-pull */
    m = R32(GE) & ~(0x3FFu << 4); R32(GE) = m | (0x155u << 4); /* PE2-6 outputs */
}
static unsigned pin_read(unsigned port, unsigned pin) {     /* input, no pull */
    const uint32_t g = 0x58020000u + 0x400u * (port == 5u ? 7u : port), two = 3u << (2u * pin);
    if (R32(g) & two) { R32(g + 12u) &= ~two; R32(g) &= ~two; pause_us(); }
    return (R32(g + 16u) >> pin) & 1u;
}
/* Rising edges on a chip's MUX line in 20 ms. The edge detector latches pulses
 * far shorter than this loop; its interrupt is never enabled in the NVIC. */
static unsigned edges(unsigned c) {
    const unsigned pin = c ? 7u : 5u, bit = 1u << pin;      /* U9 PB7, U4 PC5 */
    unsigned n = 0;
    (void)pin_read(c ? 1u : 2u, pin);
    R32(0x580244F4u) |= 1u << 1;                            /* SYSCFG clock */
    (void)R32(0x580244F4u);
    R32(0x5800040Cu) = (R32(0x5800040Cu) & ~(15u << (4u * (pin - 4u)))) | ((c ? 1u : 2u) << (4u * (pin - 4u)));
    R32(0x58000004u) &= ~bit;
    R32(0x58000000u) |= bit;
    R32(0x58000080u) |= bit;
    R32(0x58000088u) = bit;
    uint32_t t = R32(0xE0001004u);
    while (R32(0xE0001004u) - t < 1280000u)
        if (R32(0x58000088u) & bit) { R32(0x58000088u) = bit; n++; }
    R32(0x58000080u) &= ~bit;
    R32(0x58000000u) &= ~bit;
    return n;
}
#endif

static const struct { uint8_t clk, le, name; } chip[3] = {
    {4, 2, 4}, {5, 6, 9},
    {2, 4, 4},               /* U4 again with clock and latch exchanged */
};
#define DATA 3u

static void wr(unsigned c, uint32_t v) {
    pe_write(chip[c].le, 0); pause_us();
    for (int i = 31; i >= 0; i--) {
        pe_write(DATA, (v >> i) & 1u); pause_us();
        pe_write(chip[c].clk, 1); pause_us();
        pe_write(chip[c].clk, 0);
    }
    pause_us();
    pe_write(chip[c].le, 1); pause_us();
    pe_write(chip[c].le, 0); pause_us();
}
/* The same for the live sweep. The chip takes 20 MHz, this is about 1 MHz. */
static void wr_quick(unsigned c, uint32_t v) {
    pe_write(chip[c].le, 0); pause_short();
    for (int i = 31; i >= 0; i--) {
        pe_write(DATA, (v >> i) & 1u); pause_short();
        pe_write(chip[c].clk, 1); pause_short();
        pe_write(chip[c].clk, 0); pause_short();
    }
    pe_write(chip[c].le, 1); pause_short();
    pe_write(chip[c].le, 0); pause_short();
}
/* Data-sheet defaults, with both RF outputs disabled at lowest power. */
static void load(unsigned c, unsigned mux, unsigned ld, unsigned sleep) {
    wr(c, 0x00000005u | (ld << 22) | ((mux >> 3) << 18));
    wr(c, 0x6180B204u);
    wr(c, 0x0000000Bu);
    wr(c, 0x00004042u | ((mux & 7u) << 26) | (sleep ? 0x20u : 0u));
    wr(c, 0x2000FFF9u);
    wr(c, 0x007D0000u);
}

static unsigned run, cur, step, state[2];   /* run: 0 idle, 1 link test, 2 reference, 3 RF, 4 receiver search, 5 live sweep */
static uint32_t when;
static uint16_t same[2][NPORT], inv[2][NPORT];   /* [0] LD, [1] MUX */

static char *put(char *p, const char *s) { while (*s) *p++ = *s++; *p = 0; return p; }
static char *list(char *p, const uint16_t *m, const char *tail) {
    unsigned n = 0;
    for (unsigned a = 0; a < NPORT; a++) for (unsigned i = 0; i < 16u; i++) if (m[a] & (1u << i)) {
        if (++n > 4u) continue;
        *p++ = ' '; *p++ = 'P'; *p++ = "ABCDEH"[a];
        if (i > 9u) *p++ = '1';
        *p++ = (char)('0' + i % 10u);
        p = put(p, tail);
    }
    if (n > 4u) p = put(p, " ...");
    *p = 0;
    return p;
}
static unsigned any(const uint16_t *m) { unsigned r = 0; for (unsigned a = 0; a < NPORT; a++) r |= m[a]; return r; }

/* Read-only register 6 through the MUX pin; the top digit is the chip type. */
static void read_id(unsigned c) {
    unsigned port = NPORT, pin = 0;
    for (unsigned a = 0; a < NPORT && port == NPORT; a++)
        for (unsigned i = 0; i < 16u; i++) if (same[1][a] & (1u << i)) { port = a; pin = i; break; }
    if (port == NPORT) return;
    load(c, 12, 0, 0);
    pe_write(chip[c].le, 0); pause_us();
    for (int i = 31; i >= 0; i--) {
        pe_write(DATA, (6u >> i) & 1u); pause_us();
        pe_write(chip[c].clk, 1); pause_us();
        pe_write(chip[c].clk, 0); pause_us();
    }
    pe_write(chip[c].le, 1); pause_us();
    uint8_t bit[36];
    for (unsigned i = 0; i < 34u; i++) {
        pe_write(chip[c].clk, 1); pause_us(); pause_us();
        bit[i] = (uint8_t)pin_read(port, pin);
        pe_write(chip[c].clk, 0); pause_us();
    }
    pe_write(chip[c].le, 0);
    char b[80], *p = put(b, "  ID read: ");
    unsigned ok = 0;
    for (unsigned i = 0; i < 34u; i++) *p++ = (char)('0' + bit[i]);
    /* type 0111 leads the reply, after up to two idle clocks */
    for (unsigned s = 0, lead = 0; s < 3u && !lead; lead |= bit[s], s++)
        if (!bit[s] && bit[s + 1u] && bit[s + 2u] && bit[s + 3u]) ok = 1;
    put(p, ok ? "  = MAX2871\r\n" : "  (not decoded)\r\n");
    usb_send_text(b);
}

static void begin(unsigned c) {
    cur = c; step = 0;
    for (unsigned a = 0; a < NPORT; a++) same[0][a] = same[1][a] = inv[0][a] = inv[1][a] = 0xFFFFu;
    state[c == 1u] = 3;
    pins_out();
    wr(c, 0x00000005u);      /* data sheet: register 5 first, then 20 ms */
    screen_synth();
}
static void finish(void) {
    unsigned c = cur, got = any(same[0]) | any(same[1]) | any(inv[0]) | any(inv[1]);
    char b[200], *p = put(b, chip[c].name == 4 ? "U4" : "U9");
    if (c == 2u) p = put(p, " (clock and latch exchanged)");
    if (got) {
        p = put(p, " ANSWERS.\r\n  LD on:");
        p = list(p, same[0], ""); p = list(p, inv[0], " inverted");
        p = put(p, "\r\n  MUX on:");
        p = list(p, same[1], ""); p = list(p, inv[1], " inverted");
        put(p, "\r\n");
        usb_send_text(b);
        read_id(c);
    } else {
        put(p, ": no STM32 pin followed\r\n");
        usb_send_text(b);
    }
    load(c, 0, 1, 1);        /* quiet: low power, outputs off */
    if (c != 1u) state[0] = got ? 2u : 1u; else state[1] = got ? 2u : 1u;
    screen_synth();
    if (c == 0u && !got) { begin(2); return; }
    if (c != 1u) { begin(1); return; }
    usb_send_text("SYN DONE, both chips asleep, RF outputs off\r\n");
    run = 0;
}

/* ---- which clock output is each chip's reference? then lock ------------- */
/* Case 0: all clocks off. 1-3: U11 CLK0-2. 4-6: U7 CLK0-2. */
static unsigned ref_case[2], ref_mhz[2], locked[2];
static void divider_out(unsigned c) {          /* reference / 1000 on MUX */
    wr(c, 0x00400005u); wr(c, 0x6180B204u); wr(c, 0x0000000Bu);
    wr(c, 0x0C000042u | (1000u << 14)); wr(c, 0x2000FFF9u); wr(c, 0x007D0000u);
}
static int clocks(unsigned k) {
    int a = clk_only(11, k >= 1u && k <= 3u ? (int)k - 1 : -1);
    int b = clk_only(7,  k >= 4u ? (int)k - 4 : -1);
    return a < 0 || b < 0 ? -1 : k == 0u ? 1 : k <= 3u ? a : b;
}
static char *casename(char *p, unsigned k) {
    if (!k) return put(p, "all clocks off");
    p = put(p, k <= 3u ? "U11 CLK" : "U7 CLK");
    *p++ = (char)('0' + (k - 1u) % 3u); *p = 0;
    return p;
}
static char *dec(char *p, unsigned v) {
    char q[10]; unsigned n = 0;
    do { q[n++] = (char)('0' + v % 10u); v /= 10u; } while (v);
    while (n) *p++ = q[--n];
    *p = 0;
    return p;
}
/* VCO near 4 GHz, integer mode, both RF outputs off, LD = lock detect. */
static void lock_regs(unsigned c, unsigned mhz) {
    const unsigned n = 4000u / mhz, bs = mhz * 20u;
    wr(c, 0x01400005u);
    wr(c, 0x60800204u | ((bs >> 8) << 24) | ((bs & 255u) << 12));
    wr(c, 0x0000000Bu);
    wr(c, 0x00004F42u | (6u << 26));           /* lock detect on MUX too */
    wr(c, 0x00008011u);
    wr(c, 0x80000000u | (n << 15));
}
static void ref_end(void) {
    if (clocks(0) < 0) usb_send_text("CLK ERR: off not confirmed, power off to be sure\r\n");
    load(0, 0, 1, 1); load(1, 0, 1, 1);
    for (unsigned c = 0; c < 2u; c++) state[c] = locked[c] ? 4u : 2u;
    run = 0;
    screen_synth(); screen_clocks_off();
    usb_send_text("SYN DONE, both chips asleep, clocks and RF outputs off\r\n");
}
static void ref_step(void) {
    char b[120], *p;
    if (step < 14u) {                          /* even: set clocks, odd: count */
        unsigned k = step / 2u;
        if (!(step & 1u)) {
            if (clocks(k) < 0) { usb_send_text("CLK ERR, stopping\r\n"); ref_end(); return; }
        } else {
            unsigned e0 = edges(0), e1 = edges(1);
            p = put(b, "  "); p = casename(p, k);
            p = put(p, ": U4 "); p = dec(p, (e0 + 10u) / 20u);
            p = put(p, " MHz, U9 "); p = dec(p, (e1 + 10u) / 20u);
            put(p, " MHz\r\n");
            usb_send_text(b);
            for (unsigned c = 0; c < 2u; c++) {
                unsigned mhz = ((c ? e1 : e0) + 10u) / 20u;
                if (!ref_mhz[c] && mhz >= 5u && mhz <= 40u) { ref_mhz[c] = mhz; ref_case[c] = k; }
            }
        }
        step++;
        return;
    }
    /* 14-: per chip: set up, repeat after 100 ms, wait, look, hold 2 s */
    unsigned c = (step - 14u) / 26u, q = (step - 14u) % 26u;
    if (c == 2u) { ref_end(); return; }
    if (q == 0u) {
        if (!ref_mhz[c]) {
            usb_send_text(c ? "U9: no reference found\r\n" : "U4: no reference found\r\n");
            step += 26u;
            return;
        }
        if (clocks(ref_case[c]) < 0) { usb_send_text("CLK ERR, stopping\r\n"); ref_end(); return; }
        lock_regs(c, ref_mhz[c]);
    } else if (q == 1u) lock_regs(c, ref_mhz[c]);
    else if (q == 5u) {
        unsigned good = 0;
        for (unsigned i = 0; i < 50u; i++) { good += pin_read(c ? 1u : 2u, c ? 7u : 5u); pause_us(); }
        locked[c] = good == 50u;
        p = put(b, c ? "U9 reference is " : "U4 reference is ");
        p = ref_case[c] ? casename(p, ref_case[c]) : put(p, "always on");
        p = put(p, locked[c] ? ". LOCKED at " : ". NOT LOCKED at ");
        p = dec(p, 4000u / ref_mhz[c] * ref_mhz[c]);
        put(p, c ? " MHz (inside the chip only). LED should be on now\r\n" : " MHz (inside the chip only)\r\n");
        usb_send_text(b);
    } else if (q == 25u) load(c, 0, 1, 1);
    step++;
}
void synth_ref(void) {
    if (run) { usb_send_text("SYN: busy\r\n"); return; }
    screen_sample_init();
    usb_send_text("SYN REF v0.4.1, RF outputs off, about 9 s\r\n");
    pins_out();
    for (unsigned c = 0; c < 2u; c++) { ref_mhz[c] = ref_case[c] = locked[c] = 0; state[c] = 3; wr(c, 0x00000005u); }
    delay_ms(20);
    divider_out(0); divider_out(1);
    screen_synth();
    step = 0; run = 2; when = diag.heartbeat;
}

/* ---- 915 MHz test signal ------------------------------------------------ */
/* 24 MHz / 2 x 305 = 3660 MHz VCO, output divider 4 = 915 MHz, integer mode.
 * Lowest output power. MTLD also mutes the outputs whenever lock is lost. */
#define RF_SECONDS 10u
#define SWEEP_SECONDS 35u    /* approved by JoAT, 2026-12-27; 32 are used */
static unsigned sweep;
static unsigned rf_chip, rf_outs, rf_live;
static uint32_t rf_start, rf_cycles;
static uint32_t rf_r4(unsigned outs) {
    return 0x60A00404u | (240u << 12) | (outs & 1u ? 0x20u : 0u) | (outs & 2u ? 0x100u : 0u);
}
static void rf_regs(unsigned c, unsigned n) {      /* 3 MHz x n: 305 = 915, 320 = 960 */
    wr(c, 0x01400005u);
    wr(c, rf_r4(0));
    wr(c, 0x0000000Bu);
    wr(c, 0x00008F42u | (6u << 26));           /* R = 2, lock detect on MUX */
    wr(c, 0x00008011u);
    wr(c, 0x80000000u | (n << 15));
}
static unsigned rf_locked(unsigned c) {
    unsigned good = 0;
    for (unsigned i = 0; i < 50u; i++) { good += pin_read(c ? 1u : 2u, c ? 7u : 5u); pause_us(); }
    return good == 50u;
}
void synth_quiet(void) {
    screen_sample_init();                      /* port clocks, cycle counter */
    pins_out();
    for (unsigned i = 0; i < 2u; i++) { load(0, 0, 1, 1); load(1, 0, 1, 1); }
}
int synth_rf_on(void) { return run >= 3u; }
static void rx_close(void);
void synth_rf_stop(const char *why) {
    if (run < 3u) return;
    synth_quiet();
    if (run == 5u) { state[0] = state[1] = 4; vna_closed(why); }
    if (run == 4u) rx_close();
    run = 0; rf_live = 0;
    state[rf_chip] = 4;
    if (sweep) { sweep = 0; rfsw_restore(); screen_note("SWEEP OVER"); }
    screen_synth();
    usb_send_text("RF OFF, ");
    usb_send_text(why);
    usb_send_text("\r\n");
}
void synth_rf(int which, unsigned outs) {
    if (run) { usb_send_text("SYN: busy\r\n"); return; }
    synth_quiet();
    rfsw_default();
    rf_chip = which == 9; rf_outs = outs; rf_live = 0;
    step = 0; run = 3; state[rf_chip] = 3;
    screen_synth();
    wr(rf_chip, 0x00000005u);
    when = diag.heartbeat;
}
int synth_sweeping(void) { return run == 3u && sweep; }
void synth_sweep(int which, unsigned outs) {
    if (run) { usb_send_text("SYN: busy\r\n"); return; }
    synth_rf(which, outs);
    rfsw_save();
    sweep = 1;
}
static void sweep_to(unsigned n) {
    char b[48], *p = put(b, "COMBO ");
    rfsw_combo(n);
    p = dec(p, n);
    screen_note(b);
    p = put(p, ": U28="); *p++ = (char)('0' + ((n - 1u) >> 3 & 1u));
    p = put(p, " U35=");  *p++ = (char)('0' + ((n - 1u) & 1u));
    p = put(p, " U37=");  *p++ = (char)('0' + ((n - 1u) >> 1 & 1u));
    p = put(p, " U38=");  *p++ = (char)('0' + ((n - 1u) >> 2 & 1u));
    p = put(p, " U39=");  *p++ = (char)('0' + ((n - 1u) >> 4 & 1u));
    put(p, "\r\n");
    usb_send_text(b);
}
static void rf_step(void) {
    if (step < 2u) rf_regs(rf_chip, 305);
    else if (step == 6u) {
        if (!rf_locked(rf_chip)) { synth_rf_stop("the chip did not lock, nothing was sent"); return; }
        rf_start = diag.heartbeat; rf_cycles = cycles();
        rf_live = 1;
        if (sweep) rfsw_combo(1);
        wr(rf_chip, rf_r4(rf_outs));
        state[rf_chip] = 5;
        screen_synth();
        usb_send_text(rf_chip ? "RF ON: U9, 915 MHz, output" : "RF ON: U4, 915 MHz, output");
        usb_send_text(rf_outs == 3u ? "s A and B" : rf_outs == 1u ? " A" : " B");
        usb_send_text(sweep ? ", lowest power, 32 s\r\n" : ", lowest power, 10 s\r\n");
        if (sweep) sweep_to(1);
    } else if (step > 6u && !rf_locked(rf_chip)) { synth_rf_stop("lock was lost"); return; }
    if (sweep && rf_live) {
        unsigned n = (uint32_t)(diag.heartbeat - rf_start) / 1000u + 1u;
        if (n > 32u) { synth_rf_stop("all 32 combinations done, switches put back"); return; }
        if (n != sweep) { sweep = n; sweep_to(n); }
    }
    step++;
}

/* ---- receiver search ----------------------------------------------------- */
/* One chip sends 915 MHz to TX, the other gives the mixer 960 MHz, and a clock
 * chip gives the second mixer 45.005 MHz x 1, 2 or 4. If the path is complete a
 * 5 kHz tone shows up on an STM32 pin. TX is cabled to RX.
 * Round 0: U4 sends, U9 mixes. Round 1: the other way about. Each round is one
 * transmission of about 7 s with the same 10 s limit. JoAT approved running
 * both chips together, 2026-12-27.
 * Setting 0-31: U35 = 1, U37 = 2, U38 = 4, PC6 pull = 8, PC8 pull = 16. */
#define CASES 4u
static const struct { uint8_t which, mult; const char *name; } lo2[CASES] = {
    {11, 1, "U11x1"}, {11, 2, "U11x2"}, {11, 4, "U11x4"}, {7, 1, "U7x1"},
};
static unsigned rx_map, rx_pass;
static unsigned rx_round, rx_case, rx_set, rx_pin, rx_try, rx_check;
static unsigned rx_tone[ADC_PINS], rx_rms[ADC_PINS], rx_dc[ADC_PINS];
static unsigned rx_lo[ADC_PINS], rx_hi[ADC_PINS], rx_at[ADC_PINS];
static unsigned top_gain, top_case, top_set, top_pin;
static void rx_close(void) {
    adc_end();
    rfsw_unpull();
    rfsw_restore();
    int bad = clk_if(11, 0) < 0;
    bad |= clk_if(7, 0) < 0;
    if (bad) usb_send_text("CLK ERR: off not confirmed, power off to be sure\r\n");
    state[0] = state[1] = 4;
    screen_clocks_off();
    screen_note("RX OVER");
}
static void rx_switches(unsigned n) {
    rfsw_combo(1u + (n & 7u) + (rx_round ? 8u : 0u) + 16u);      /* U28 picks the sender, U39 on */
    rfsw_pull(n >> 3 & 1u, n >> 4 & 1u);
}
static void rx_send(unsigned on) { wr(rx_round, rf_r4(on ? 1u : 0u)); }     /* output A */
static void rx_begin(void) {
    synth_quiet();
    rf_live = 0; step = 0; rx_case = rx_set = rx_pin = rx_try = rx_check = 0;
    top_gain = 0; top_case = CASES;
    run = 4; state[0] = state[1] = 3;
    screen_synth();
    screen_note(rx_round ? "RX ROUND 2" : "RX ROUND 1");
    wr(0, 5u); wr(1, 5u);
    when = diag.heartbeat;
}
void synth_rx(int map) {
    if (run) { usb_send_text("SYN: busy\r\n"); return; }
    screen_sample_init();
    rfsw_default();
    rfsw_save();
    int e = adc_begin(map);
    if (e) {
        char b[40], *p = put(b, "RX: converter failed at step "); p = dec(p, (unsigned)e); put(p, "\r\n");
        usb_send_text(b);
        adc_end();
        return;
    }
    rx_map = (unsigned)map; rx_pass = 0;
    if (map) {
        usb_send_text("RX MAP v0.4.1, PA6, U4 sends 915 MHz, U9 mixes 960 MHz\r\npass sender/mixer outputs, U28 U39, then U35 U37 U38 = 000 100 010 110 001 101 011 111\r\n");
        rx_round = 0;
        rx_begin();
        return;
    }
    usb_send_text("RX SCAN v0.4.1, cable from TX to RX, two rounds of about 7 s\r\nround clock setting then tone/all for");
    for (unsigned k = 0; k < ADC_PINS; k++) { usb_send_text(" "); usb_send_text(adc_name(k)); }
    usb_send_text("\r\n");
    rx_round = 0;
    rx_begin();
}
static void rx_line(const char *head, unsigned n, const unsigned *a, const unsigned *b) {
    char t[180], *p = t;
    *p++ = 'R'; *p++ = (char)('1' + rx_round); *p++ = ' ';
    p = put(p, rx_case < CASES ? lo2[rx_case].name : "check"); *p++ = ' ';
    p = put(p, head); p = dec(p, n);
    for (unsigned k = 0; k < ADC_PINS; k++) {
        *p++ = ' '; p = dec(p, a[k]);
        if (b) { *p++ = '/'; p = dec(p, b[k]); }
    }
    put(p, "\r\n");
    usb_send_text(t);
}
static void rx_next_round(void) {
    if (rx_round) { synth_rf_stop("RX DONE"); return; }
    synth_quiet();
    if (clk_if(11, 0) < 0 || clk_if(7, 0) < 0) { synth_rf_stop("clock chip error"); return; }
    rx_round = 1;
    rx_begin();
}
/* RX:MAP. Which outputs are on, for the sender and for the mixer chip. */
static const struct { uint8_t tx, lo; const char *name; } maps[6] = {
    {1, 1, "A/A"}, {1, 2, "A/B"}, {2, 2, "B/B"}, {3, 2, "AB/B"}, {3, 1, "AB/A"}, {0, 3, "-/AB"},
};
static void map_step(void) {
    static unsigned v[8];
    if (!rx_set && !rx_pin) {
        if (!rx_case && !rx_pass && clk_if(7, 1) < 0) { synth_rf_stop("clock chip error"); return; }
        wr(0, rf_r4(maps[rx_case].tx));
        wr(1, rf_r4(maps[rx_case].lo));
        delay_ms(5);
    }
    rfsw_combo(rx_set * 8u + rx_pin + 1u);
    delay_ms(3);
    unsigned all, dc;
    adc_read(4, &v[rx_pin], &all, &dc);          /* PA6 */
    if (!rx_case && rx_set == 2u && rx_pin == 7u) {      /* the strongest setting: show raw range */
        unsigned lo, hi, cr;
        char c[80], *q = put(c, rx_pass ? "converter plain:" : "converter linear:");
        adc_span(&lo, &hi, &cr);
        q = put(q, " low "); q = dec(q, lo); q = put(q, " high "); q = dec(q, hi); q = put(q, " control ");
        for (int i = 28; i >= 0; i -= 4) *q++ = "0123456789ABCDEF"[(cr >> i) & 15u];
        put(q, "\r\n");
        usb_send_text(c);
    }
    if (++rx_pin < 8u) return;
    rx_pin = 0;
    char b[120], *p = b;
    *p++ = 'M'; *p++ = (char)('1' + rx_pass); *p++ = ' ';
    p = put(p, maps[rx_case].name); *p++ = ' ';
    *p++ = (char)('0' + (rx_set & 1u)); *p++ = (char)('0' + (rx_set >> 1));
    for (unsigned i = 0; i < 8u; i++) { *p++ = ' '; p = dec(p, v[i]); }
    put(p, "\r\n");
    usb_send_text(b);
    if (++rx_set < 4u) return;
    rx_set = 0;
    if (++rx_case < 6u) return;
    rx_case = 0;
    if (!rf_locked(0) || !rf_locked(1)) { synth_rf_stop("lock was lost"); return; }
    if (++rx_pass == 2u) { synth_rf_stop("RX DONE"); return; }
    adc_end();                                   /* second pass: as in v0.3.39 */
    if (adc_begin(0)) synth_rf_stop("converter failed");
}
static void rx_step(void) {
    if (!rf_live) {                            /* slow part: lock both chips */
        if ((uint32_t)(diag.heartbeat - when) < 100u) return;
        when = diag.heartbeat;
        if (step < 2u) { rf_regs(rx_round, 305); rf_regs(!rx_round, 320); }
        if (step++ < 6u) return;
        if (!rf_locked(0) || !rf_locked(1)) {
            usb_send_text(rf_locked(0) ? "U9 did not lock\r\n" : "U4 did not lock\r\n");
            if (++rx_try == 4u) { synth_rf_stop("no lock after 4 tries, nothing was sent"); return; }
            synth_quiet();
            wr(0, 5u); wr(1, 5u);
            step = 0;
            return;
        }
        rf_start = diag.heartbeat; rf_cycles = cycles(); rf_live = 1;
        rx_send(1);
        wr(!rx_round, rf_r4(3u));              /* mixer signal on both outputs */
        state[0] = state[1] = 5;
        usb_send_text(rx_round ? "RF ON: U9 915 MHz to TX, U4 960 MHz to the mixer\r\n" : "RF ON: U4 915 MHz to TX, U9 960 MHz to the mixer\r\n");
        return;
    }
    if (rx_map) { map_step(); return; }
    if (rx_case < CASES) {
        if (!rx_set && !rx_pin) {
            int other = lo2[rx_case].which == 11 ? 7 : 11;
            int s = clk_if(other, 0) < 0 ? -1 : clk_if(lo2[rx_case].which, lo2[rx_case].mult);
            if (s < 0) { synth_rf_stop("clock chip error"); return; }
            if (!s) { usb_send_text(lo2[rx_case].name); usb_send_text(" clock did not lock\r\n"); }
            for (unsigned k = 0; k < ADC_PINS; k++) { rx_hi[k] = 0; rx_lo[k] = ~0u; rx_at[k] = 0; }
        }
        if (!rx_pin) { rx_switches(rx_set); delay_ms(3); }
        adc_read(rx_pin, &rx_tone[rx_pin], &rx_rms[rx_pin], &rx_dc[rx_pin]);
        if (rx_tone[rx_pin] > rx_hi[rx_pin]) { rx_hi[rx_pin] = rx_tone[rx_pin]; rx_at[rx_pin] = rx_set; }
        if (rx_tone[rx_pin] < rx_lo[rx_pin]) rx_lo[rx_pin] = rx_tone[rx_pin];
        if (++rx_pin < ADC_PINS) return;
        rx_pin = 0;
        rx_line("", rx_set, rx_tone, rx_rms);
        if (++rx_set < 32u) return;
        rx_line("dc", 0, rx_dc, 0);
        for (unsigned k = 0; k < ADC_PINS; k++) if (rx_hi[k] - rx_lo[k] > top_gain) {
            top_gain = rx_hi[k] - rx_lo[k]; top_case = rx_case; top_set = rx_at[k]; top_pin = k;
        }
        rx_set = 0; rx_case++;
        if (!rf_locked(0) || !rf_locked(1)) synth_rf_stop("lock was lost");
        return;
    }
    /* best place found: sender on and off, five times */
    if (top_case == CASES) { rx_next_round(); return; }
    if (!rx_check) {
        (void)clk_if(lo2[top_case].which == 11 ? 7 : 11, 0);
        if (clk_if(lo2[top_case].which, lo2[top_case].mult) < 0) { synth_rf_stop("clock chip error"); return; }
        rx_switches(top_set);
        char b[80], *p = put(b, "R"); *p++ = (char)('1' + rx_round);
        p = put(p, " best: "); p = put(p, adc_name(top_pin)); p = put(p, " with "); p = put(p, lo2[top_case].name);
        p = put(p, " setting "); p = dec(p, top_set); put(p, ", sender on/off:");
        usb_send_text(b);
    }
    rx_send(!(rx_check & 1u));
    delay_ms(5);
    unsigned tone, all, dc;
    adc_read(top_pin, &tone, &all, &dc);
    char b[16], *p = b;
    *p++ = rx_check & 1u ? '/' : ' ';
    dec(p, tone);
    usb_send_text(b);
    if (++rx_check < 10u) return;
    usb_send_text("\r\n");
    rx_next_round();
}

/* ---- live sweep ----------------------------------------------------------- */
/* Fractional mode, 24 MHz / 2 = 12 MHz steps cut in 4000, so 3 kHz at the VCO.
 * The output divider is a power of two that keeps the VCO at 3 to 6 GHz. JoAT
 * approved 25 to 5950 MHz, lowest power, until stopped, with an antenna, on
 * 2026-12-30. MTLD mutes the output until the new frequency is locked.
 * U9 must run exactly 45 MHz above U4: U9 gets the nearest 3 kHz step, and what
 * is 45 MHz below that is always a whole number of steps for U4 too, because
 * U4's divider is never the smaller one and 45 MHz = 15000 steps. */
static void vco_quick(unsigned c, unsigned d, unsigned n) {
    wr_quick(c, 0x60800404u | (d << 20) | (240u << 12) | 0x20u);
    wr_quick(c, ((n / 4000u) << 15) | ((n % 4000u) << 3));
}
void synth_tune(unsigned khz) {
    unsigned d = 0, e = 0;
    if (run != 5u || khz < 25000u || khz > 5950000u) return;
    while (((khz + 45000u) << e) < 3000000u) e++;
    const unsigned lo = (((khz + 45000u) << e) + 1u) / 3u;
    /* U4 in units of 3 kHz / 2^e */
    const unsigned u = lo - (15000u << e);
    while (d < 7u && ((u * 3u) << d) >> e < 3000000u) d++;
    if (d < e) d = e;
    vco_quick(0, d, u << (d - e)); vco_quick(1, e, lo);
}
/* ---- U9 as a receiver tuner, for SIGINT ----------------------------------- */
/* VCO in units of 3 kHz (12 MHz / 4000). The chip has 64 overlapping VCO bands.
 * Its own search takes 0.3 ms at every change. Holding a band by hand (register
 * 3) skips that: measured on 2026-12-30, U9 then follows ramps of 500 kHz per
 * ms. Reading the band back (register 6) left the chip without its search, so
 * the bands are found by trying them and watching lock detect. */
#ifdef HOST
static void bits(uint32_t v, unsigned n) {
    for (; n--; v <<= 1) { pe_write(DATA, v >> 31); pe_write(5, 1); pe_write(5, 0); }
}
#else
/* The top n bits of v to U9, about 0.7 us each: data changes with the falling clock */
static void bits(uint32_t v, unsigned n) {
    for (; n--; v <<= 1) {
        R32(GE + 24u) = (1u << 21) | (v >> 31 ? 1u << 3 : 1u << 19);
        __asm__ volatile ("dsb sy" ::: "memory");
        R32(GE + 24u) = 1u << 5;
        __asm__ volatile ("dsb sy" ::: "memory");
    }
    R32(GE + 24u) = 1u << 21;
}
#endif
static void latch(void) { pe_write(6, 1); pause_short(); pe_write(6, 0); }
static void wr_lo(uint32_t v) { bits(v, 32); latch(); }
static unsigned lo_first;                       /* bits sent between the two samples of a pair: 0, the test also tries 8 */
static unsigned lo_d, lo_n, lo_f, lo_u;
static uint32_t lo_word(void) { return (lo_n << 15) | (lo_f << 3); }
void synth_lo_open(void) {                          /* after synth_vna_open: U4 asleep, U9 in 3 kHz steps */
    if (run != 5u) return;
    wr(0, 0x60800404u | (240u << 12));
    wr(0, 0x00008E42u | (6u << 26) | 0x20u);
    wr(1, 0x20008001u | (4000u << 3));
    lo_d = 99;
}
/* div: output divider as a power of two; vco in 3 kHz; band 0 to 63 */
void synth_lo_set(unsigned div, unsigned vco, unsigned band) {
    if (run != 5u || div > 6u || band > 63u || vco < 1000000u || vco > 2000000u) return;
    wr_lo(0x0200000Bu | (band << 26));
    if (div != lo_d) { lo_d = div; wr_lo(0x60800404u | (div << 20) | (240u << 12) | 0x20u); }
    lo_n = vco / 4000u; lo_f = vco % 4000u;
    wr_lo(lo_word());
}
int synth_lo_locked(void) {
    for (unsigned i = 0; i < 12u; i++) { if (!pin_read(1, 7)) return 0; pause_us(); }
    return 1;
}
/* A step of the ramp in two parts, one after each sample. */
void synth_ramp_by(unsigned u) { lo_u = u; lo_first = 0; }
void synth_ramp_first(unsigned n) { lo_first = n; }
void synth_ramp_a(void) {
    lo_f += lo_u;
    if (lo_f >= 4000u) { lo_f -= 4000u; lo_n++; }
    if (lo_first) bits(lo_word(), lo_first);
}
void synth_ramp_b(void) { bits(lo_word() << lo_first, 32u - lo_first); latch(); }
int synth_vna_open(void) {
    if (run) return 0;
    synth_quiet();
    run = 5; state[0] = state[1] = 5;
    wr(0, 5u); wr(1, 5u);
    delay_ms(20);
    for (unsigned k = 0; k < 2u; k++) {
        for (unsigned c = 0; c < 2u; c++) {
            wr(c, 0x01400005u);
            wr(c, 0x60800404u | (240u << 12));      /* outputs off */
            wr(c, 0x0000000Bu);
            wr(c, 0x00008E42u | (6u << 26));        /* R = 2, fractional lock detect on MUX */
            wr(c, 0x20008001u | (4000u << 3));      /* steps of 1/4000 */
            wr(c, 300u << 15);
        }
        delay_ms(20);
    }
    return 1;
}
int synth_vna_locked(void) {
    for (unsigned i = 0; i < 20u; i++) {
        if (!pin_read(2, 5) || !pin_read(1, 7)) return 0;
        pause_us();
    }
    return 1;
}

int synth_busy(void) { return (int)run; }
int synth_state(int which) { return (int)state[which == 9]; }
void synth_check(void) {
    if (run) { usb_send_text("SYN: busy\r\n"); return; }
    screen_sample_init();
    usb_send_text("SYN CHECK v0.4.1, RF outputs off, about 5 s\r\n");
    run = 1; when = diag.heartbeat;
    begin(0);
}
void synth_off(void) {
    if (run) { usb_send_text("SYN: busy\r\n"); return; }
    screen_sample_init();
    pins_out();
    load(0, 0, 1, 1); load(1, 0, 1, 1);
    usb_send_text("SYN both chips asleep, RF outputs off\r\n");
}
/* Each step holds its level 100 ms, so an LED on LD is seen to blink. */
void synth_poll(void) {
    /* two clocks, so a stalled tick count cannot stretch the transmission */
    if ((run == 3u || run == 4u) && rf_live && ((uint32_t)(diag.heartbeat - rf_start) >= (sweep ? SWEEP_SECONDS : RF_SECONDS) * 1000u ||
                                 cycles() - rf_cycles >= (sweep ? SWEEP_SECONDS : RF_SECONDS) * 64000000u)) {
        synth_rf_stop(sweep ? "35 second limit" : "10 seconds done");
        return;
    }
    if (run == 4u) { rx_step(); return; }
    if (!run || run == 5u || (uint32_t)(diag.heartbeat - when) < 100u) return;
    when = diag.heartbeat;
    if (run == 2u) { ref_step(); return; }
    if (run == 3u) { rf_step(); return; }
    if (step) {              /* look at the result of the previous order */
        unsigned k = (step - 1u) / STEPS, high = (step - 1u) & 1u;
        for (unsigned a = 0; a < NPORT; a++) {
            uint16_t dn, up, m = screen_sample(a, &dn, &up);
            uint16_t hi = dn & up & m, lo = (uint16_t)(~dn & ~up) & m;
            same[k][a] &= high ? hi : lo;
            inv[k][a]  &= high ? lo : hi;
        }
    }
    if (step == 2u * STEPS) { finish(); return; }
    unsigned high = step & 1u;
    if (step < STEPS) load(cur, 0, high ? 3u : 0u, 0);
    else              load(cur, high ? 1u : 2u, 0, 0);
    step++;
}
