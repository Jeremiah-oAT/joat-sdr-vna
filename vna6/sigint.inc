/* SIGINT and FOX HUNT for the VNA6: receive only, antenna on RX. Included by
 * vna.c. GPL-3.0-or-later. Screens, service names and method follow JoAT SDR
 * for the NanoVNA-F V3; the receiver does not. It hears about 17 kHz, so U9
 * sweeps over the range without gaps while the converter runs.
 *
 * LO is 45 MHz above the signal. Levels are in half dB of the power behind the
 * second mixer. Floor = 20th percentile of 256 neighbouring points, the lowest
 * within 40 MHz, so that a wide signal does not hide itself. What stands out is looked at again with the LO 45 MHz below, which removes images 90 MHz
 * away. FOX HUNT stays on one frequency. */
#define IFK 45000u
#define SGX 14
#define SGY 62
#define SGH 140
#define SGCOL 216
#define SGROW 6
#define NPK 16
#define SGMAX 66000u
#define SGCELLS 121u                            /* VCO bands are known every 25 MHz from 3 to 6 GHz */
#define RAMP_N 1500u
#ifdef HOST
static uint8_t sg_cur[SGMAX], sg_base[SGMAX];
static uint32_t sg_raw[RAMP_N];
#else                                           /* the 512 KB at 0x24000000 are free while the main firmware runs */
#define sg_cur  ((uint8_t *)0x24000000u)
#define sg_base ((uint8_t *)0x24010800u)
#define sg_raw  ((uint32_t *)0x24021000u)
#endif
/* Two parts at most: fine up to split, coarse above. st in kHz per point. */
typedef struct { const char *name; uint32_t f0, split, f1; uint16_t st0, st1; } SgRange;
static const SgRange sgr[6] = {
    {"ALL", 25000, 1000000, 5925000, 25, 200}, {"118-174", 118000, 174000, 174000, 10, 10}, {"400-512", 400000, 512000, 512000, 10, 10},
    {"300-930", 300000, 930000, 930000, 25, 25}, {"2.4 GHZ", 2400000, 2500000, 2500000, 25, 25}, {"5 GHZ", 5150000, 5925000, 5925000, 200, 200}};
typedef struct { uint32_t f; uint16_t wide; uint8_t ex, ok; } SgPeak;      /* wide: MHz x 10, 0 = narrow */
static SgPeak sg_pk[NPK];
static struct { uint32_t f; uint8_t ex, foc; } sg_rd[SGROW];
static struct { uint32_t f; uint8_t real, left; } sg_seen[32];
static uint8_t sg_col[SGCOL], sg_drawn[SGCOL], sg_band[SGCELLS], sg_fl[SGMAX / 256u + 1u];
static unsigned sg_map, sg_r, sg_thr, sg_learn, sg_hold, sg_blk, sg_npk, sg_pass, sg_ms, sg_sn, sg_bad, sg_clip, sg_miss, sg_us;
static uint32_t sg_pos, sg_t0, sg_tmap;
static int sg_pick;                             /* -1 none, 0.. a line, sg_shown() = type a frequency */
static const uint8_t sg_thr_db[4] = {12, 8, 18, 25};
static unsigned sg_n0(void) { return (sgr[sg_r].split - sgr[sg_r].f0) / sgr[sg_r].st0; }
static unsigned sg_n(void) { return sg_n0() + (sgr[sg_r].f1 - sgr[sg_r].split) / sgr[sg_r].st1; }
static uint32_t sg_khz(unsigned i) { const unsigned n = sg_n0(); return i < n ? sgr[sg_r].f0 + i * sgr[sg_r].st0 : sgr[sg_r].split + (i - n) * sgr[sg_r].st1; }
static unsigned sg_at(uint32_t f) { return f < sgr[sg_r].split ? (f - sgr[sg_r].f0) / sgr[sg_r].st0 : sg_n0() + (f - sgr[sg_r].split) / sgr[sg_r].st1; }
static uint32_t sg_step_at(uint32_t f) { return f < sgr[sg_r].split ? sgr[sg_r].st0 : sgr[sg_r].st1; }
static uint32_t sg_rad(uint32_t f) { return f < 1000000u ? 150u : f < 2300000u ? 3000u : 20000u; }   /* closer than this is one signal */
static uint32_t apart(uint32_t a, uint32_t b) { return a > b ? a - b : b - a; }
static unsigned sg_nb(void) { const unsigned b = sg_n() / 256u; return b ? b : 1u; }
static unsigned sg_b0(unsigned b) { return sg_n() * b / sg_nb(); }
/* kHz; the first match wins */
static const struct { uint32_t a, b; const char *n; } svc[] = {
    {26960, 27410, "CB"}, {28000, 29700, "10M HAM"}, {50000, 54000, "6M HAM"}, {87500, 108000, "FM RADIO"}, {108000, 137000, "AIRBAND"},
    {144000, 148000, "2M HAM"}, {151820, 154600, "VHF / MURS"}, {156000, 162025, "MARINE / VHF"}, {162390, 162560, "NOAA WX"},
    {137000, 174000, "VHF RADIO"}, {174000, 216000, "TV"}, {222000, 225000, "1.25M HAM"}, {314000, 316000, "315 REMOTES"},
    {225000, 400000, "MIL AIR"}, {433050, 434790, "433 ISM"}, {462540, 462740, "FRS / GMRS"}, {467540, 467740, "FRS / GMRS"},
    {420000, 450000, "70CM HAM"}, {400000, 470000, "UHF RADIO"}, {470000, 608000, "TV"}, {614000, 698000, "CELL"},
    {698000, 806000, "CELL / SAFETY"}, {806000, 894000, "CELL / RADIO"}, {902000, 928000, "915 ISM"}, {928000, 960000, "CELL"},
    {1088000, 1092000, "ADS-B"}, {960000, 1215000, "AVIATION"}, {1240000, 1300000, "23CM HAM"}, {1559000, 1610000, "GPS / GNSS"},
    {1710000, 2200000, "CELL / DECT"}, {2400000, 2484000, "WIFI / BT"}, {2484000, 2700000, "CELL"}, {3300000, 4000000, "5G CELL"},
    {5150000, 5925000, "5 GHZ WIFI"}, {5925000, 6400000, "WIFI 6E"}, {0, 0, 0}};
static const char *sg_svc(uint32_t f) { for (unsigned i = 0; svc[i].n; i++) if (f >= svc[i].a && f <= svc[i].b) return svc[i].n; return ""; }
static char *put_f3(char *p, uint32_t khz) {
    p = dec(p, khz / 1000u); *p++ = '.'; *p++ = (char)('0' + khz / 100u % 10u); *p++ = (char)('0' + khz / 10u % 10u); *p++ = (char)('0' + khz % 10u); *p = 0;
    return p;
}

/* ---- receiver ------------------------------------------------------------ */
static float lg(float x) {                      /* 10 log10, good to 0.1 dB */
    union { float f; uint32_t u; } p;
    if (x < 0.01f) return -20.f;
    p.f = x;
    const int e = (int)(p.u >> 23) - 127;
    p.u = (p.u & 0x7FFFFFu) | 0x3F800000u;
    const float m = p.f - 1.f;
    return 3.0103f * ((float)e + m + m * (1.f - m) * (0.442502f + m * (-0.275166f + m * 0.143f)));
}
static uint8_t half_db(float power) { const float v = 2.f * lg(power) + 0.5f; return (uint8_t)(v < 0 ? 0 : v > 255.f ? 255 : (int)v); }
static unsigned lo_cell(uint32_t vco) { const unsigned j = (vco - 1000000u + 4166u) * 3u / 25000u; return j < SGCELLS ? j : SGCELLS - 1u; }
static unsigned lo_div_of(uint32_t khz) { unsigned d = 0; while ((khz << d) < 3000000u) d++; return d; }
/* One VCO band per call: the middle one of those that lock. */
static int sg_map_step(void) {
    static unsigned lo;
    const unsigned j = sg_map;
    if (!j) lo = 0;
    int a = -1, b = -1;
    const uint32_t vco = j ? (j < 120u ? 1000000u + j * 25000u / 3u : 1998400u) : 1000400u;
    for (unsigned k = lo; k < 64u; k++) {
        synth_lo_set(1, vco, k);
        hw_us(300);
        if (synth_lo_locked()) { if (a < 0) a = (int)k; b = (int)k; }
        else if (a >= 0 || k > lo + 14u) { if (a >= 0 || j) break; }
    }
    if (a >= 0) { lo = (unsigned)a; sg_band[j] = (uint8_t)((a + b) / 2); } else { sg_band[j] = 255; sg_miss++; }
    if (++sg_map < SGCELLS) return 0;
    sg_tmap = diag.heartbeat;
    return 1;
}
static int lo_to(uint32_t khz) {                /* 1 = locked */
    if (khz < 25000u || khz > 5995000u) return 0;
    const unsigned d = lo_div_of(khz);
    const uint32_t vco = ((khz << d) + 1u) / 3u;
    unsigned v = sg_band[lo_cell(vco)];
    if (v > 63u) return 0;
    synth_lo_set(d, vco, v);
    hw_us(200);
    if (synth_lo_locked()) return 1;
    hw_us(400);
    if (synth_lo_locked()) return 1;
    sg_bad++;
    return 0;
}
/* Mean power without the DC level. *over: near the end of the converter's range. */
static float power(const uint32_t *x, unsigned n, int *over) {
    uint32_t s = 0, lo = ~0u, hi = 0;
    for (unsigned i = 0; i < n; i++) { s += x[i]; if (x[i] < lo) lo = x[i]; if (x[i] > hi) hi = x[i]; }
    const float m = (float)s / (float)n;
    float e = 0;
    for (unsigned i = 0; i < n; i++) { const float d = (float)x[i] - m; e += d * d; }
    if (over) *over = lo < 4000u || hi > 127000u;
    return e / (float)n;
}
/* Level at one frequency in dB. below: LO on the other side. -99: not possible */
static float sg_look(uint32_t f, int below, unsigned n, int *over) {
    if (over) *over = 0;
    if ((below && f < 70000u) || !lo_to(below ? f - IFK : f + IFK)) return -99.f;
    adc_pairs(PA6, sg_raw, n, 0);
    return lg(power(sg_raw, n, over));
}
/* A piece of the range without a gap: from LO frequency `from` up to `to` at
 * most. Fills sg_cur and returns where it stopped. */
static uint32_t sg_piece(uint32_t from, uint32_t to) {
    const unsigned d = lo_div_of(from), fine_part = from - IFK < sgr[sg_r].split && sg_step_at(from - IFK) < 100u;
    uint32_t vco = ((from << d) + 1u) / 3u;
    const unsigned j = lo_cell(vco);
    /* this VCO band ends here, or the divider changes at 6 GHz */
    uint32_t end = 1000000u + (2u * j + 1u) * 25000u / 6u;
    if (end > 2000000u - 20u || j + 1u == SGCELLS) end = 2000000u;
    uint32_t stop = ((to << d) + 1u) / 3u;
    if (from - IFK < sgr[sg_r].split && to - IFK > sgr[sg_r].split) stop = (((sgr[sg_r].split + IFK) << d) + 1u) / 3u;
    if (stop > end) stop = end;
    /* 5 kHz per 20 us where signals are narrow, 20 kHz above 1 GHz */
    const unsigned rate = fine_part ? 5u : 20u, u = ((rate << d) + 1u) / 3u;
    unsigned n = (stop - vco + u - 1u) / u;
    if (!n) n = 1;
    if (n > RAMP_N - 16u) n = RAMP_N - 16u;
    const uint32_t next = vco + n * u >= stop ? stop : vco + n * u;
    /* ten steps early, because the filter answers about three steps late */
    const uint32_t early = vco > 1000000u + 10u * u ? vco - 10u * u : vco;
    const unsigned skip = (vco - early) / u;
    const uint32_t c0 = hw_cycles();
    const unsigned v = sg_band[j];
    unsigned total = n + skip + 3u;
    if (early + total * u > 2000000u) total = (2000000u - early) / u;
    int ok = 0;
    if (v < 64u) {
        synth_lo_set(d, early, v);
        hw_us(150);
        ok = synth_lo_locked();
        if (!ok) { hw_us(500); ok = synth_lo_locked(); }
    }
    if (ok) {
        synth_ramp_by(u);
        const uint32_t c1 = hw_cycles();
        adc_pairs(PA6, sg_raw, total, 1);
        sg_us = (hw_cycles() - c1) / 64u * 10u / total;
    } else sg_bad++;
    (void)c0;
    uint32_t s = 0;
    for (unsigned i = 0; i < total; i++) s += sg_raw[i];
    float m = (float)s / (float)total, w[5] = {0, 0, 0, 0, 0}, sum = 0;
    unsigned last = ~0u;
    float top = 0;
    for (unsigned i = 0; i < total; i++) {
        if (sg_raw[i] < 4000u || sg_raw[i] > 127000u) sg_clip = ok ? 1u : sg_clip;
        const float x = (float)sg_raw[i] - m, e = ok ? x * x : 0;
        sum += e - w[i % 5u]; w[i % 5u] = e;
        /* the middle of these five steps, minus the delay of the filter */
        const int k = (int)i - 2 - 3 - (int)skip;
        if (k < 0 || k >= (int)n) continue;
        const uint32_t f = ((vco + (unsigned)k * u) * 3u >> d) - IFK;
        if (f < sgr[sg_r].f0 || f >= sgr[sg_r].f1) continue;
        const unsigned at = sg_at(f);
        if (at != last) { if (last != ~0u) sg_cur[last] = half_db(top); last = at; top = 0; }
        if (sum > top) top = sum;
    }
    if (last != ~0u) sg_cur[last] = half_db(top);
    const uint32_t khz = (next * 3u + (1u << d) - 1u) >> d;
    return next >= 2000000u ? 6000000u >> d : khz > from ? khz : from + 1u;
}

/* ---- drawing ------------------------------------------------------------- */
#define PANEL 0x10A2u
static void sg_rowbox(int y, int w, uint16_t c) { screen_fill(8, y, w, 2, c); screen_fill(8, y + 30, w, 2, c); screen_fill(8, y, 2, 32, c); screen_fill(8 + w - 2, y, 2, 32, c); }
static unsigned sg_shown(void) { return sg_npk < SGROW ? sg_npk : SGROW; }
static void sg_row(unsigned k) {
    const int y = 244 + (int)k * 34;
    char t[24], *p;
    screen_fill(8, y, 660, 32, BLACK);
    if (k < sg_npk) {
        const SgPeak *q = &sg_pk[k];
        const uint16_t c = q->ex >= 70u ? RED : CYAN;
        (void)put_f3(t, q->f);
        screen_text(16, y + 5, t, 3, GREEN);
        p = t; *p++ = '+'; p = dec(p, q->ex / 2u); put(p, " DB");
        screen_text(196, y + 5, t, 3, q->ex >= 70u ? RED : WHITE);
        int w = q->ex * 110 / 120;
        if (w > 110) w = 110;
        screen_fill(330, y + 9, 110, 14, DARK);
        screen_fill(330, y + 9, w, 14, c);
        screen_text(452, y + 9, sg_svc(q->f), 2, GREY);
    }
    if (sg_pick == (int)k) sg_rowbox(y, 660, WHITE);
}
static void sg_rows(void) {
    for (unsigned k = 0; k < SGROW; k++) {
        const uint32_t f = k < sg_npk ? sg_pk[k].f : 0;
        const uint8_t x = k < sg_npk ? sg_pk[k].ex : 0, o = sg_pick == (int)k;
        if (sg_rd[k].f == f && sg_rd[k].ex / 2u == x / 2u && sg_rd[k].foc == o) continue;
        sg_row(k);
        sg_rd[k].f = f; sg_rd[k].ex = x; sg_rd[k].foc = o;
    }
}
static void sg_status(void) {
    char t[64], *p;
    screen_fill(8, 452, 660, 24, BLACK);
    if (sg_map < SGCELLS) { screen_text(14, 456, "TUNING THE RECEIVER...", 2, GREY); return; }
    if (sg_miss > SGCELLS / 4u) { screen_text(14, 456, "RECEIVER ERROR - U9 DOES NOT LOCK", 2, RED); return; }
    if (sg_clip) { screen_text(14, 456, "STRONG SIGNAL CLOSE BY - RECEIVER OVERLOADED", 2, RED); return; }
    if (sg_learn > 1u) { screen_text(14, 456, "LEARNING THIS ROOM. KEEP YOUR TARGET OFF.", 2, AMBER); return; }
    if (sg_pick >= 0 && sg_pick == (int)sg_shown()) { screen_text(14, 456, "PRESS HUNT TO TYPE A FREQUENCY", 2, WHITE); return; }
    if (!sg_pass) { screen_text(14, 456, "FIRST PASS...", 2, GREY); return; }
    p = put(t, sg_npk ? "PICK A SIGNAL TO HUNT IT" : "NOTHING ABOVE THE LIMIT");
    if (sg_ms) { p = put(p, "   PASS "); p = dec(p, sg_ms / 1000u); *p++ = '.'; *p++ = (char)('0' + sg_ms / 100u % 10u); put(p, " S"); }
    screen_text(14, 456, t, 2, GREY);
}
static void sg_bar(unsigned c) {                /* full height = +50 dB */
    int h = sg_col[c] * SGH / 100;
    const int x = SGX + (int)c * 3, limit = sg_thr_db[sg_thr] * 2 * SGH / 100;
    sg_drawn[c] = sg_col[c];
    if (h > SGH) h = SGH;
    screen_fill(x, SGY, 3, SGH - h, BLACK);
    if (h < limit) screen_fill(x, SGY + SGH - limit, 3, 1, DARK);
    screen_fill(x, SGY + SGH - h, 3, h, sg_col[c] >= 2u * sg_thr_db[sg_thr] ? RED : CYAN);
}
static void box(int x, int y, int w, int h, uint16_t c) { screen_fill(x, y, w, 1, c); screen_fill(x, y + h - 1, w, 1, c); screen_fill(x, y, 1, h, c); screen_fill(x + w - 1, y, 1, h, c); }
static void sg_keys(void);
static void sg_draw(void) {
    char t[24], *p;
    screen_fill(0, 0, 800, 480, BLACK);
    screen_text(10, 10, "SIGINT", 4, GREEN);
    screen_text(180, 8, "ANTENNA ON RX", 2, GREY);
    screen_text(180, 28, "RECEIVE ONLY - THE SENDER IS OFF", 2, GREY);
    box(SGX - 2, SGY - 2, SGCOL * 3 + 4, SGH + 4, GREY);
    for (unsigned c = 0; c < SGCOL; c++) sg_bar(c);
    (void)dec(t, sgr[sg_r].f0 / 1000u);
    screen_text(SGX, SGY + SGH + 8, t, 2, GREY);
    if (!sg_r) screen_text(SGX + (int)(sg_n0() * SGCOL / sg_n()) * 3 - 24, SGY + SGH + 8, "1000", 2, GREY);
    p = dec(t, sgr[sg_r].f1 / 1000u); put(p, " MHZ");
    int w = 0;
    while (t[w]) w++;
    screen_text(SGX + SGCOL * 3 - 12 * w, SGY + SGH + 8, t, 2, GREY);
    for (unsigned k = 0; k < SGROW; k++) { sg_rd[k].f = 1; sg_rd[k].foc = 9; }
    sg_rows(); sg_keys(); sg_status();
}

/* ---- finding signals ------------------------------------------------------ */
static void sg_reset(void) {
    sg_pos = 0; sg_blk = sg_npk = sg_pass = sg_ms = sg_clip = 0; sg_pick = -1; sg_t0 = diag.heartbeat;
    for (unsigned c = 0; c < SGCOL; c++) sg_col[c] = 0;
    for (unsigned k = 0; k < 32u; k++) sg_seen[k].left = 0;
    for (unsigned k = 0; k < sizeof sg_fl; k++) sg_fl[k] = 0;
    for (unsigned i = 0; i < SGMAX / 4u; i++) ((uint32_t *)(void *)sg_cur)[i] = 0;
}
static void sg_sort(void) {
    const uint32_t was = sg_pick >= 0 && sg_pick < (int)sg_shown() ? sg_pk[sg_pick].f : 0;
    for (unsigned i = 1; i < sg_npk; i++) {
        const SgPeak p = sg_pk[i];
        unsigned j = i;
        while (j && sg_pk[j - 1u].ex < p.ex) { sg_pk[j] = sg_pk[j - 1u]; j--; }
        sg_pk[j] = p;
    }
    if (!was) return;                           /* the choice stays with its signal */
    sg_pick = -1;
    for (unsigned k = 0; k < sg_shown(); k++) if (apart(sg_pk[k].f, was) <= sg_rad(was)) { sg_pick = (int)k; return; }
    sg_keys();
}
static uint32_t sg_reach(uint32_t f, uint32_t width) { return width / 2u + sg_rad(f); }
static void sg_add(uint32_t f, uint8_t ex, uint32_t width) {
    const uint16_t wide = (uint16_t)(width / 100u);
    for (unsigned k = 0; k < sg_npk; k++) if (apart(f, sg_pk[k].f) <= sg_reach(f, width)) {
        if (!sg_hold || ex > sg_pk[k].ex) { sg_pk[k].ex = ex; sg_pk[k].f = f; sg_pk[k].wide = wide; }
        sg_pk[k].ok = 1;
        for (unsigned m = k + 1u; m < sg_npk; m++)      /* other pieces of the same wide signal */
            if (width && apart(f, sg_pk[m].f) <= width / 2u) { sg_pk[m] = sg_pk[--sg_npk]; m--; }
        return;
    }
    if (sg_npk < NPK) sg_npk++;
    else {                                      /* full: the weakest goes */
        unsigned w = 0;
        for (unsigned k = 1; k < NPK; k++) if (sg_pk[k].ex < sg_pk[w].ex) w = k;
        if (sg_pk[w].ex >= ex) return;
        sg_pk[w] = sg_pk[NPK - 1u];
    }
    sg_pk[sg_npk - 1u].f = f; sg_pk[sg_npk - 1u].ex = ex; sg_pk[sg_npk - 1u].ok = 1; sg_pk[sg_npk - 1u].wide = wide;
}
static int sg_known(uint32_t f) {
    for (unsigned k = 0; k < 32u; k++) if (sg_seen[k].left && apart(f, sg_seen[k].f) <= 2u * sg_step_at(f)) return sg_seen[k].real;
    return -1;
}
static uint8_t sg_ex(unsigned i, int fl) {
    int x = (int)sg_cur[i] - fl;
    if (sg_learn == 1u) { const int y = (int)sg_cur[i] - (int)sg_base[i]; if (y < x) x = y; }
    return (uint8_t)(x < 0 ? 0 : x);
}
/* Is it there with the LO on the other side too? Short bursts get three
 * chances. A point of the ramp adds up five steps, so it reads 7 dB more than a
 * standing look at the same power. */
static int sg_real(uint32_t f, unsigned level, unsigned fl) {
    const float a = (float)level / 2.f - 16.f, b = (float)fl / 2.f - 2.f, want = a > b ? a : b;
    if (apart(f, 90000u) < 300u) return 1;      /* the LO would be on 45 MHz itself */
    if (f >= 70000u) {
        for (unsigned k = 0; k < 3u; k++) if (sg_look(f, 1, 60, 0) > want) return 1;
        return 0;
    }
    /* too low for that: is the same thing 90 MHz up? */
    return sg_look(f + 90000u, 0, 60, 0) < sg_look(f, 0, 60, 0) - 8.f;
}
/* Centre of a narrow signal, on a 2.5 kHz grid */
static uint32_t sg_centre(uint32_t f) {
    float lv[17], top = -99.f, a = 0, b = 0;
    for (int i = 0; i < 17; i++) { lv[i] = sg_look((uint32_t)((int)f + (i - 8) * 5), 0, 25, 0); if (lv[i] > top) top = lv[i]; }
    for (int i = 0; i < 17; i++) if (lv[i] > top - 6.f) { a += (float)(i - 8) * 5.f; b += 1.f; }
    if (b < 1.f || b > 9.f) return f;           /* gone, or wide */
    const float c = a / b + 1.5f;               /* the filter sits 1.5 kHz low */
    return (uint32_t)((int)f + (int)(c < 0 ? c - 0.5f : c + 0.5f));
}
static void sg_block(unsigned a, unsigned b) {  /* points a to b - 1 are fresh */
    uint16_t h[256];
    for (unsigned i = 0; i < 256u; i++) h[i] = 0;
    /* one point is missing at each change of the divider */
    for (unsigned i = a; i < b; i++) { if (!sg_cur[i] && i) sg_cur[i] = sg_cur[i - 1u]; h[sg_cur[i]]++; }
    unsigned fl = 0, s = 0;
    while (fl < 255u && (s += h[fl]) <= (b - a) / 5u) fl++;
    sg_fl[sg_blk] = (uint8_t)fl;
    /* blocks further on still have the floor of the pass before */
    for (unsigned k = 0; k < sg_nb(); k++) if (sg_fl[k] && sg_fl[k] < fl && apart(sg_khz(sg_b0(k)), sg_khz(a)) <= 40000u) fl = sg_fl[k];
    const unsigned thr = 2u * sg_thr_db[sg_thr], n = sg_n();
    if (sg_learn < 2u) {
        const uint32_t fa = sg_khz(a), fb = sg_khz(b - 1u);
        for (unsigned k = 0; k < sg_npk; k++) if (sg_pk[k].f >= fa && sg_pk[k].f <= fb) sg_pk[k].ok = 0;
        uint32_t got[6], far[6];
        for (unsigned ng = 0; ng < 6u;) {
            unsigned bi = ~0u, bx = thr - 1u;
            for (unsigned i = a; i < b; i++) {
                const unsigned x = sg_ex(i, (int)fl);
                if (x <= bx) continue;
                const uint32_t f = sg_khz(i);
                int near = 0;
                for (unsigned k = 0; k < ng; k++) near |= apart(f, got[k]) <= far[k];
                if (!near) { bx = x; bi = i; }
            }
            if (bi == ~0u) break;
            uint32_t f = sg_khz(bi) + sg_step_at(sg_khz(bi)) / 2u;
            /* how wide? up to 6 points may be missing in between */
            unsigned l = bi, r = bi;
            for (unsigned i = bi; i-- > 0u && l - i < 7u;) if (sg_ex(i, (int)fl) >= thr) l = i;
            for (unsigned i = bi + 1u; i < b && i - r < 7u; i++) if (sg_ex(i, (int)fl) >= thr) r = i;
            uint32_t width = sg_khz(r) - sg_khz(l);
            if (width < 1200u) width = 0;
            const uint32_t peak = f;
            if (width) f = sg_khz(l) + width / 2u;
            got[ng] = f; far[ng++] = sg_reach(f, width);
            int real = sg_known(f);
            if (real < 0) {
                real = sg_real(peak, sg_cur[bi], fl);
                sg_seen[sg_sn].f = f; sg_seen[sg_sn].real = (uint8_t)real; sg_seen[sg_sn].left = real ? 8 : 3;
                sg_sn = (sg_sn + 1u) & 31u;
            }
            if (real) {
                if (f < 1000000u && !width) f = sg_centre(f);
                sg_add(f, (uint8_t)bx, width);
            } else for (unsigned i = a; i < b; i++)     /* image: off the chart too */
                if (apart(sg_khz(i), f) <= sg_reach(f, width) && sg_cur[i] > fl + 8u) sg_cur[i] = (uint8_t)(fl + 8u);
        }
        for (unsigned k = 0; k < sg_npk; k++) if (!sg_pk[k].ok) {   /* not heard this time */
            sg_pk[k].ok = 1;
            if (sg_hold) continue;
            if (sg_pk[k].ex < thr + 12u) { sg_pk[k] = sg_pk[--sg_npk]; k--; } else sg_pk[k].ex = (uint8_t)(sg_pk[k].ex - 12u);
        }
    }
    for (unsigned c = a * SGCOL / n; c <= (b - 1u) * SGCOL / n; c++) {
        unsigned i0 = c * n / SGCOL, i1 = (c + 1u) * n / SGCOL, m = 0;
        if (i1 <= i0) i1 = i0 + 1u;
        for (unsigned i = i0 < a ? a : i0; i < (i1 > b ? b : i1); i++) { const unsigned x = sg_ex(i, (int)fl); if (x > m) m = x; }
        if (i0 < a && sg_col[c] > m) m = sg_col[c];     /* the other half was drawn just now */
        if (sg_hold && m < sg_col[c]) m = sg_col[c];
        sg_col[c] = (uint8_t)m;
        if (sg_drawn[c] != sg_col[c]) sg_bar(c);
    }
    if (sg_learn < 2u) { sg_sort(); if (mode == M_SIG) sg_rows(); }
}
static void sg_step(void) {
    if (sg_map < SGCELLS) { if (sg_map_step()) { sg_status(); sg_t0 = diag.heartbeat; } return; }
    if (sg_miss > SGCELLS / 4u) return;
    const uint32_t to = sgr[sg_r].f1 + IFK;
    if (!sg_pos) sg_pos = sgr[sg_r].f0 + IFK;
    sg_pos = sg_piece(sg_pos, to);
    const int done = sg_pos >= to;
    const unsigned at = done ? sg_n() : sg_at(sg_pos - IFK);
    while (sg_blk < sg_nb() && sg_b0(sg_blk + 1u) <= at) { sg_block(sg_b0(sg_blk), sg_b0(sg_blk + 1u)); sg_blk++; }
    const int x = (int)(at * (SGCOL * 3u) / sg_n());
    screen_fill(SGX, SGY + SGH + 4, x, 2, GREEN);
    screen_fill(SGX + x, SGY + SGH + 4, SGCOL * 3 - x, 2, DARK);
    if (!done) return;
    sg_pos = 0; sg_blk = 0; sg_pass++;
    for (unsigned k = 0; k < 32u; k++) if (sg_seen[k].left) sg_seen[k].left--;
    sg_ms = diag.heartbeat - sg_t0; sg_t0 = diag.heartbeat;
    if (sg_learn > 1u) {                        /* loudest of two passes, plus 3 dB for flutter */
        const int first = sg_learn == 3u;
        for (unsigned i = 0; i < sg_n(); i++) {
            const unsigned q = sg_cur[i] > 249u ? 255u : sg_cur[i] + 6u;
            if (first || q > sg_base[i]) sg_base[i] = (uint8_t)q;
        }
        if (--sg_learn == 1u) { sg_npk = 0; sg_pick = -1; sg_rows(); sg_keys(); }
    }
    sg_status();
    sg_clip = 0;
    if (diag.heartbeat - sg_tmap > 300000u) { sg_map = sg_miss = 0; }    /* the bands move a little with temperature */
}

/* ---- FOX HUNT ------------------------------------------------------------- */
#define FXN 216
#define FXY 316
#define FXH 116
static uint32_t fx_f;
static unsigned fx_wide, fx_have, fx_cnt, fx_sig, fx_tn, fx_low, fx_weak, fx_up, fx_mt, fx_odd, fx_over, fx_digit;
static uint8_t fx_h[FXN];
static float fx_nz, fx_pk, fx_mx, fx_lv, fx_tr[16], fx_off;
static const char fx_tip[] = "HOLD AT CHEST AND TURN. WEAKEST: FOX IS BEHIND";
/* No gain control was found in this receiver. Very close to a fox the signal is
 * taken from another switch setting, where it only leaks through. */
static void fx_weaker(unsigned w) { fx_weak = w; fx_up = 0; rfsw_combo(w ? 22 : 24); hw_us(300); }
static void fx_reset(void) {
    fx_have = fx_cnt = fx_tn = fx_low = fx_sig = fx_over = 0; fx_pk = fx_lv = 0; fx_mx = -1e9f; fx_off = 40.f;
    for (unsigned i = 0; i < FXN; i++) fx_h[i] = 0;
    fx_weaker(0);
}
static void fx_msg(const char *t, uint16_t c) { fx_mt = 60; screen_fill(8, 450, 660, 26, BLACK); screen_text(14, 454, t, 2, c); }
static void fx_col(unsigned c) {
    int h = fx_h[c] * FXH / 80;
    if (h > FXH) h = FXH;
    screen_fill(SGX + (int)c * 3, FXY, 3, FXH - h, BLACK);
    screen_fill(SGX + (int)c * 3, FXY + FXH - h, 3, h, CYAN);
}
static void fx_freq(void) {
    char t[24], *p = put_f3(t, fx_f);
    screen_fill(8, 52, 660, 44, BLACK);
    int n = 0;
    while (t[n]) n++;
    put(p, " MHZ");
    screen_text(14, 56, t, 4, WHITE);
    if (mode == M_FOXF) {                       /* digit 0 is the kHz; skip the point */
        const int at = n - 1 - (int)fx_digit - (fx_digit > 2u);
        screen_fill(14 + (at < 0 ? 0 : at) * 24, 90, 20, 4, GREEN);
    } else screen_text(330, 68, sg_svc(fx_f), 2, GREY);
}
static void fx_show(void) {
    char t[24], *p = t;
    int v = (int)(fx_lv + 0.5f);
    if (v < 0) v = 0;
    if (fx_have) { *p++ = '+'; dec(p, (unsigned)v); } else put(p, "--");
    screen_fill(8, 100, 240, 64, BLACK);
    screen_text(14, 102, t, 8, fx_have && fx_sig ? GREEN : GREY);
    screen_text(210, 136, "DB", 3, GREY);
    float a = 0, b = 0;
    unsigned na = 0, nb = 0;
    for (unsigned i = 0; i < fx_tn && i < 16u; i++) { const float q = fx_tr[(fx_tn - 1u - i) & 15u]; if (i < 4u) { a += q; na++; } else { b += q; nb++; } }
    const char *s = "LISTENING...";
    uint16_t c = GREY;
    if (fx_have) {
        if (!fx_sig) s = "NO SIGNAL";
        else if (nb < 4u) { s = "SIGNAL"; c = WHITE; }
        else {
            const float d = a / (float)na - b / (float)nb;
            if (d > 2.f) { s = "STRONGER"; c = GREEN; } else if (d < -2.f) { s = "WEAKER"; c = RED; } else { s = "STEADY"; c = WHITE; }
        }
    }
    screen_fill(290, 104, 340, 34, BLACK);
    screen_text(290, 104, s, 4, c);
    p = put(t, "PEAK +"); p = dec(p, (unsigned)(fx_pk + 0.5f)); put(p, fx_weak ? "  VERY CLOSE" : "");
    screen_fill(290, 144, 340, 18, BLACK);
    screen_text(290, 144, t, 2, GREY);
    int w = v * FXN * 3 / 80, m = (int)(fx_pk * (float)(FXN * 3) / 80.f);
    if (w > FXN * 3) w = FXN * 3;
    if (m > FXN * 3 - 3) m = FXN * 3 - 3;
    screen_fill(SGX, 184, w, 64, v < 20 ? GREY : v < 40 ? GREEN : v < 60 ? CYAN : RED);
    screen_fill(SGX + w, 184, FXN * 3 - w, 64, PANEL);
    if (m > w) screen_fill(SGX + m, 184, 3, 64, WHITE);
}
static void fx_draw(void) {
    char t[8];
    screen_fill(0, 0, 800, 480, BLACK);
    screen_text(10, 10, "FOX HUNT", 4, GREEN);
    screen_text(230, 8, "ANTENNA ON RX", 2, GREY);
    screen_text(230, 28, "RECEIVE ONLY", 2, GREY);
    fx_freq();
    box(SGX - 2, 182, FXN * 3 + 4, 68, GREY);
    for (int k = 0; k <= 80; k += 20) { (void)dec(t, (unsigned)k); screen_text(SGX + k * FXN * 3 / 80 - (k == 80 ? 22 : k ? 10 : 0), 256, t, 2, GREY); }
    screen_text(14, 290, "LAST 45 SECONDS", 2, GREY);
    box(SGX - 2, FXY - 2, FXN * 3 + 4, FXH + 4, GREY);
    for (unsigned i = 0; i < FXN; i++) fx_col(i);
    sg_keys(); fx_show(); fx_msg(fx_tip, GREY); fx_mt = 0;
}
/* narrow: 17 kHz at the frequency. wide: the loudest of five places in 200 kHz */
static float fx_read(uint32_t f, int *over) {
    if (!fx_wide) return sg_look(f, 0, 150, over);
    float top = -99.f;
    *over = 0;
    for (int k = -2; k <= 2; k++) { int o; const float v = sg_look((uint32_t)((int)f + k * 50), 0, 40, &o); if (v > top) top = v; *over |= o; }
    return top;
}
static void fx_ref(void) {                      /* noise = quietest of six places well away from the signal */
    static const uint8_t k[3] = {3, 7, 12};
    const int u = fx_f < 1000000u ? 1000 : 5000;
    fx_nz = 1e9f;
    for (int i = 0; i < 6; i++) {
        const int f = (int)fx_f + (i & 1 ? -1 : 1) * k[i / 2] * u;
        int o;
        if (f < 25000 || f > 5925000) continue;
        const float v = fx_read((uint32_t)f, &o);
        if (v > -90.f && v < fx_nz) fx_nz = v;
    }
    fx_low = fx_nz < 1e8f;
}
static void fx_step(void) {
    int over;
    if (!fx_low) { fx_ref(); if (!fx_low) { if (!fx_mt) fx_msg("RECEIVER ERROR - NO LOCK", RED); return; } }
    float v = fx_read(fx_f, &over);
    if (v < -90.f) return;
    if (over && !fx_weak) {                     /* overloaded: change over, and remember how much that takes away */
        fx_weaker(1);
        int o;
        const float q = fx_read(fx_f, &o);
        if (q > fx_nz + 6.f && v - q > 10.f && v - q < 70.f) fx_off = v - q;
        return;
    }
    float c = v + (fx_weak ? fx_off : 0);
    if (fx_weak && c < fx_nz + 50.f) { if (++fx_up >= 30u) { fx_weaker(0); return; } } else fx_up = 0;
    if (!fx_weak && c < fx_nz) fx_nz = c;
    if (c - fx_nz > fx_mx) fx_mx = c - fx_nz;
    if (over) fx_over = 1;
    static uint32_t last;
    if (diag.heartbeat - last < 100u) return;
    last = diag.heartbeat;
    fx_lv = fx_mx < 0 ? 0 : fx_mx; fx_mx = -1e9f; fx_have = 1; fx_sig = fx_lv >= (fx_wide ? 8.f : 6.f);
    fx_tr[fx_tn & 15u] = fx_lv;
    if (++fx_tn >= 1u << 20) fx_tn = 16;
    if (fx_lv > fx_pk) fx_pk = fx_lv;
    if ((fx_odd ^= 1u)) {
        for (unsigned i = 0; i + 1u < FXN; i++) if (fx_h[i] != fx_h[i + 1u]) { fx_h[i] = fx_h[i + 1u]; fx_col(i); }
        fx_h[FXN - 1u] = (uint8_t)(fx_lv > 80.f ? 80.f : fx_lv);
        fx_col(FXN - 1u);
    }
    if (fx_over) { fx_over = 0; fx_msg("OVERLOAD: VERY CLOSE. USE A SMALLER ANTENNA", RED); }
    if (fx_mt && !--fx_mt) { fx_msg(fx_tip, GREY); fx_mt = 0; }
    fx_show();
}
static void fx_find(void) {                     /* a signal up to 30 kHz off: centre on it, else listen wide */
    int o;
    fx_msg("FINDING THE CENTRE...", WHITE);
    if (!fx_low) fx_ref();
    float top = -99.f;
    uint32_t at = fx_f;
    fx_wide = 0;
    unsigned wide = 0;
    for (int i = -12; i <= 12; i++) {
        const uint32_t f = (uint32_t)((int)fx_f + i * 10);
        const float v = sg_look(f, 0, 100, &o);
        if (v > top) { top = v; at = f; }
        if (v > fx_nz + 10.f) wide++;
    }
    if (top < fx_nz + 6.f) { fx_msg("NOTHING HERE RIGHT NOW", RED); return; }
    if (wide > 12u) { fx_wide = 1; fx_reset(); fx_draw(); fx_msg("WIDE SIGNAL: LISTENING WIDE", AMBER); return; }
    fx_f = sg_centre(at);
    fx_reset(); fx_draw(); fx_msg("CENTRED ON THE SIGNAL", GREEN);
}

/* ---- keys ----------------------------------------------------------------- */
static void sg_keys(void) {
    char t[8], *p;
    switch (mode) {
    case M_SIG:
        key(0, "HOME", "", CYAN); key(1, "RANGE", sgr[sg_r].name, CYAN); key(2, "PICK", sg_npk ? "NEXT" : "", CYAN);
        if (sg_pick >= 0) key(3, "HUNT", "", GREEN); else key(3, "MORE", "", CYAN);
        break;
    case M_SIGM:
        p = t; *p++ = '+'; p = dec(p, sg_thr_db[sg_thr]); put(p, " DB");
        key(0, "BACK", "", CYAN); key(1, "IGN ROOM", sg_learn > 1u ? "LEARNING" : sg_learn ? "ON" : "OFF", CYAN);
        key(2, "ABOVE", t, CYAN); key(3, "HOLD", sg_hold ? "ON" : "OFF", CYAN);
        break;
    case M_FOX:
        key(0, "BACK", "", CYAN); key(1, "CENTRE", "FIND IT", CYAN); key(2, "WIDTH", fx_wide ? "WIDE" : "NARROW", CYAN); key(3, "FREQ", "TYPE IT", CYAN);
        break;
    default:
        key(0, "DONE", "", GREEN); key(1, "DIGIT", "< LEFT", CYAN); key(2, "MINUS", "", CYAN); key(3, "PLUS", "", CYAN);
        break;
    }
}
static void fx_go(uint32_t f, int wide) { fx_f = f; fx_wide = (unsigned)wide; mode = M_FOX; fx_reset(); fx_draw(); }
static void sg_back(void) { fx_weaker(0); mode = M_SIG; sg_pos = 0; sg_blk = 0; sg_t0 = diag.heartbeat; sg_ms = 0; sg_draw(); }
static void sg_press(unsigned k) {
    static const uint32_t ten[7] = {1, 10, 100, 1000, 10000, 100000, 1000000};
    switch (mode * 4u + k) {
    case M_SIG * 4 + 0: mode = M_HOME; synth_rf_stop("SIGINT"); home(); break;
    case M_SIG * 4 + 1: sg_r = (sg_r + 1u) % 6u; sg_learn = 0; sg_reset(); sg_draw(); break;
    case M_SIG * 4 + 2: sg_pick = sg_pick > (int)sg_shown() - 1 ? -1 : sg_pick + 1; sg_rows(); sg_keys(); sg_status(); break;
    case M_SIG * 4 + 3:
        if (sg_pick < 0) { mode = M_SIGM; sg_keys(); }
        else if (sg_pick < (int)sg_shown()) fx_go(sg_pk[sg_pick].f, sg_pk[sg_pick].f >= 1000000u || sg_pk[sg_pick].wide);
        else { if (!fx_f) fx_f = 146565; fx_digit = 3; fx_wide = 0; mode = M_FOXF; fx_reset(); fx_draw(); }
        break;
    case M_SIGM * 4 + 0: mode = M_SIG; sg_keys(); break;
    case M_SIGM * 4 + 1: sg_learn = sg_learn ? 0u : 3u; if (sg_learn) { sg_npk = 0; sg_pick = -1; sg_pos = 0; sg_blk = 0; sg_rows(); } sg_keys(); sg_status(); break;
    case M_SIGM * 4 + 2: sg_thr = (sg_thr + 1u) & 3u; sg_npk = 0; sg_pick = -1; for (unsigned c = 0; c < SGCOL; c++) sg_bar(c); sg_rows(); sg_keys(); break;
    case M_SIGM * 4 + 3: sg_hold = !sg_hold; sg_keys(); break;
    case M_FOX * 4 + 0: sg_back(); break;
    case M_FOX * 4 + 1: fx_find(); break;
    case M_FOX * 4 + 2: fx_wide = !fx_wide; fx_reset(); fx_draw(); break;
    case M_FOX * 4 + 3: fx_digit = 3; mode = M_FOXF; sg_keys(); fx_freq(); break;
    case M_FOXF * 4 + 0: mode = M_FOX; fx_reset(); fx_draw(); break;
    case M_FOXF * 4 + 1: fx_digit = (fx_digit + 1u) % 7u; fx_freq(); break;
    case M_FOXF * 4 + 2: if (fx_f >= 25000u + ten[fx_digit]) fx_f -= ten[fx_digit]; fx_freq(); break;
    case M_FOXF * 4 + 3: if (fx_f + ten[fx_digit] <= 5925000u) fx_f += ten[fx_digit]; fx_freq(); break;
    default: break;
    }
}
static int sg_start(void) {
    if (synth_busy()) { usb_send_text("SIGINT: busy\r\n"); return 0; }
    if (!screen_take()) { usb_send_text("SIGINT: the screen is not ready\r\n"); return 0; }
    buttons_init(1);
    screen_sample_init();
    rfsw_default();
    rfsw_save();
    const int e = adc_begin(1), c = clk_if(7, 1);
    if (e || c != 1 || !synth_vna_open()) {
        usb_send_text("SIGINT: converter or clock chip failed\r\n");
        adc_end(); (void)clk_if(7, 0); rfsw_restore();
        note = "HARDWARE FAULT, SEE THE TERMINAL";
        mode = M_HOME; home();
        return 0;
    }
    synth_lo_open();
    rfsw_combo(24);
    on = 1; cal_step = cal_run = data_row = 0;
    sg_map = sg_miss = sg_bad = 0; sg_learn = 0;
    mode = M_SIG;
    sg_reset(); sg_draw();
    usb_send_text("SIGINT on, antenna on RX, the sender U4 is asleep\r\n");
    return 1;
}
static unsigned sg_say;                         /* SIG:DIAG, a line at a time */
static void sg_report(void) {
    static uint32_t since;
    char b[200], *p = b;
    if (!sg_say || (!usb_idle() && diag.heartbeat - since < 200u)) return;
    since = diag.heartbeat;
    const unsigned r = sg_say++ - 1u;
    if (!r) {
        p = put(p, "SIG v0.3.54 range "); p = put(p, sgr[sg_r].name); p = put(p, " passes "); p = dec(p, sg_pass); p = put(p, " ms "); p = dec(p, sg_ms);
        p = put(p, " step us/10 "); p = dec(p, sg_us); p = put(p, " no lock "); p = dec(p, sg_bad); p = put(p, " bands missing "); p = dec(p, sg_miss);
    } else if (r < 8u) { p = put(p, "MAP"); for (unsigned i = (r - 1u) * 18u; i < r * 18u && i < SGCELLS; i++) { *p++ = ' '; p = dec(p, sg_band[i]); } }
    else if (r < 40u) {                         /* noise: the middle level of 32 parts of the range */
        const unsigned a = sg_n() * (r - 8u) / 32u, z = sg_n() * (r - 7u) / 32u;
        uint16_t h[256];
        for (unsigned i = 0; i < 256u; i++) h[i] = 0;
        for (unsigned i = a; i < z; i++) h[sg_cur[i]]++;
        unsigned q[3] = {0, 0, 255}, s = 0;
        for (unsigned i = 0; i < 256u; i++) { if (s <= (z - a) / 5u) q[0] = i; if (s <= (z - a) / 2u) q[1] = i; if (h[i]) q[2] = i; s += h[i]; }
        p = put(p, "FLOOR "); p = dec(p, sg_khz(a) / 1000u); p = put(p, " MHz: ");
        for (unsigned i = 0; i < 3u; i++) { p = dec(p, q[i] / 2u); *p++ = ' '; }
        *p = 0;
    } else if (r < 40u + sg_npk) {
        const SgPeak *k = &sg_pk[r - 40u];
        p = put(p, "PEAK "); p = put_f3(p, k->f); p = put(p, " MHz +"); p = dec(p, k->ex / 2u); p = put(p, " dB wide "); p = dec(p, k->wide * 100u); p = put(p, " kHz "); p = put(p, sg_svc(k->f));
    } else { p = put(p, "SIG END"); sg_say = 0; }
    put(p, "\r\n");
    usb_send_text(b);
}
static void sg_poll(void) {
    sg_report();
    if (mode == M_SIG || mode == M_SIGM) sg_step(); else if (mode == M_FOX && sg_map >= SGCELLS) fx_step();
    else if (sg_map < SGCELLS) (void)sg_map_step();
}
/* SIG, SIG:DIAG, SIG:OFF, FOX:146.565 */
int vna_sigint_command(const char *s) {
    if (same(s, "SIG:DIAG")) { if (on && mode >= M_SIG) sg_say = 1; else usb_send_text("Start SIGINT first\r\n"); return 1; }
    if (same(s, "SIG:OFF")) { if (on && mode >= M_SIG) { mode = M_HOME; synth_rf_stop("SIGINT"); home(); } return 1; }
    if (same(s, "SIG")) { if (on && mode >= M_SIG) return 1; mode = M_HOME; synth_rf_stop("SIGINT"); (void)sg_start(); return 1; }
    if (s[0] != 'F' || s[1] != 'O' || s[2] != 'X' || s[3] != ':') return 0;
    s += 4;
    unsigned mhz_ = 0, khz = 0, w = 100;
    if (!num(&s, &mhz_)) return 0;
    if (*s == '.') for (s++; *s >= '0' && *s <= '9'; s++, w /= 10u) khz += (unsigned)(*s - '0') * w;
    if (*s) return 0;
    khz += mhz_ * 1000u;
    if (khz < 25000u || khz > 5925000u) { usb_send_text("FOX: 25 to 5925 MHz\r\n"); return 1; }
    if (!(on && mode >= M_SIG)) { mode = M_HOME; synth_rf_stop("fox hunt"); if (!sg_start()) return 1; }
    fx_go(khz, khz >= 1000000u);
    return 1;
}
