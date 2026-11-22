/*
 * JoAT SDR Antenna Analyzer for the NanoVNA-H: connects joat_ui.c to the NanoVNA-D measurement core.
 * Replaces the stock ui.c and plot.c. Input, touch, touch calibration and DFU code are taken from
 * NanoVNA-D ui.c, Copyright (c) 2019-2023 Dmitry (DiSlord), based on NanoVNA by TAKAHASHI Tomohiro (edy555).
 * Changes Copyright (c) 2026 JoAT.
 *
 * This is free software; you can redistribute it and/or modify it under the terms of the GNU General
 * Public License as published by the Free Software Foundation; either version 3, or (at your option)
 * any later version. It is distributed WITHOUT ANY WARRANTY; see the GNU General Public License.
 */
#include "nanovna.h"
#include "hal.h"
#include <string.h>
#include "si5351.h"
#include "joat_h.h"

#pragma GCC optimize ("Os")

/* ===================================================================================== */
/*  Buttons and touch (from NanoVNA-D ui.c)                                              */
/* ===================================================================================== */
#define EVT_BUTTON_SINGLE_CLICK     0x01
#define EVT_BUTTON_DOWN_LONG        0x04
#define EVT_UP                      0x10
#define EVT_DOWN                    0x20
#define EVT_REPEAT                  0x40
#define BUTTON_DOWN_LONG_TICKS      MS2ST(500)
#define BUTTON_REPEAT_TICKS         MS2ST(120)
#define BUTTON_DEBOUNCE_TICKS       MS2ST( 20)
#define BUTTON_DOWN                 (1<<GPIOA_LEVER1)
#define BUTTON_PUSH                 (1<<GPIOA_PUSH)
#define BUTTON_UP                   (1<<GPIOA_LEVER2)
#define READ_BUTTONS()              (palReadPort(GPIOA) & (BUTTON_DOWN | BUTTON_PUSH | BUTTON_UP))
#define EVT_TOUCH_NONE              0
#define EVT_TOUCH_DOWN              1
#define EVT_TOUCH_PRESSED           2
#define EVT_TOUCH_RELEASED          3
#define TOUCH_INTERRUPT_ENABLED     1
#define CALIBRATION_OFFSET          16
#define TOUCH_MARK_W                9
#define TOUCH_MARK_H                9
#define TOUCH_MARK_X                4
#define TOUCH_MARK_Y                4
static const uint8_t touch_bitmap[]={
  _BMP16(0b0000100000000000), _BMP16(0b0100100100000000), _BMP16(0b0010101000000000),
  _BMP16(0b0000100000000000), _BMP16(0b1111011110000000), _BMP16(0b0000100000000000),
  _BMP16(0b0010101000000000), _BMP16(0b0100100100000000), _BMP16(0b0000100000000000) };

uint8_t operation_requested = OP_NONE;
static uint16_t  last_button = 0;
static systime_t last_button_down_ticks;
static systime_t last_button_repeat_ticks;
static uint8_t touch_status_flag = 0;
static uint8_t last_touch_status = EVT_TOUCH_NONE;
static int16_t last_touch_x, last_touch_y;

static uint16_t get_buttons(void) {
  uint16_t cur_button = READ_BUTTONS();
#ifdef __FLIP_DISPLAY__
  if (VNA_MODE(VNA_MODE_FLIP_DISPLAY) && (((cur_button>>GPIOA_LEVER1)^(cur_button>>GPIOA_LEVER2))&1)) cur_button^= (1<<GPIOA_LEVER1)|(1<<GPIOA_LEVER2);
#endif
  return cur_button;
}

static uint16_t btn_check(void) {
  systime_t ticks;
  while (TRUE) {
    ticks = chVTGetSystemTimeX();
    if (ticks - last_button_down_ticks > BUTTON_DEBOUNCE_TICKS) break;
    chThdSleepMilliseconds(2);
  }
  uint16_t status = 0;
  uint16_t cur_button = get_buttons();
  uint16_t button_set = (last_button ^ cur_button) & cur_button;
  last_button_down_ticks = ticks;
  last_button = cur_button;
  if (button_set & BUTTON_PUSH) status |= EVT_BUTTON_SINGLE_CLICK;
  if (button_set & BUTTON_UP)   status |= EVT_UP;
  if (button_set & BUTTON_DOWN) status |= EVT_DOWN;
  return status;
}

static uint16_t btn_wait_release(void) {
  while (TRUE) {
    systime_t ticks = chVTGetSystemTimeX();
    systime_t dt = ticks - last_button_down_ticks;
    chThdSleepMilliseconds(10);
    uint16_t cur_button = get_buttons();
    uint16_t changed = last_button ^ cur_button;
    if (changed) {
      last_button = cur_button;
      last_button_down_ticks = ticks;
      return 0;
    }
    if (dt > BUTTON_DOWN_LONG_TICKS && ticks > last_button_repeat_ticks) {
      uint16_t status = 0;
      if (cur_button & BUTTON_DOWN) status |= EVT_DOWN | EVT_REPEAT;
      if (cur_button & BUTTON_UP)   status |= EVT_UP | EVT_REPEAT;
      last_button_repeat_ticks = ticks + BUTTON_REPEAT_TICKS;
      if (status) return status;
    }
  }
}

static int touch_measure_y(void) {
  palClearPad(GPIOB, GPIOB_XN);
  palSetPadMode(GPIOA, GPIOA_YP, PAL_MODE_INPUT_ANALOG);
  return adc_single_read(ADC_TOUCH_Y);
}
static int touch_measure_x(void) {
  palSetPad(GPIOB, GPIOB_YN);
  palClearPad(GPIOA, GPIOA_YP);
  palSetPadMode(GPIOB, GPIOB_YN, PAL_MODE_OUTPUT_PUSHPULL);
  palSetPadMode(GPIOA, GPIOA_YP, PAL_MODE_OUTPUT_PUSHPULL);
  palSetPadMode(GPIOB, GPIOB_XN, PAL_MODE_INPUT);
  palSetPadMode(GPIOA, GPIOA_XP, PAL_MODE_INPUT_ANALOG);
  return adc_single_read(ADC_TOUCH_X);
}
static inline int touch_status(void) { return adc_single_read(ADC_TOUCH_Y) > TOUCH_THRESHOLD; }
static void touch_prepare_sense(void) {
  palSetPadMode(GPIOB, GPIOB_YN, PAL_MODE_INPUT);
  palSetPadMode(GPIOA, GPIOA_YP, PAL_MODE_INPUT_PULLDOWN);
  palSetPad(GPIOB, GPIOB_XN);
  palSetPad(GPIOA, GPIOA_XP);
  palSetPadMode(GPIOB, GPIOB_XN, PAL_MODE_OUTPUT_PUSHPULL);
  palSetPadMode(GPIOA, GPIOA_XP, PAL_MODE_OUTPUT_PUSHPULL);
}

#ifdef __REMOTE_DESKTOP__
static uint8_t touch_remote = REMOTE_NONE;
void remote_touch_set(uint16_t state, int16_t x, int16_t y) {
  touch_remote = state;
  if (x != -1) last_touch_x = x;
  if (y != -1) last_touch_y = y;
  handle_touch_interrupt();
}
#endif

static void touch_start_watchdog(void) {
  if (touch_status_flag & TOUCH_INTERRUPT_ENABLED) return;
  touch_status_flag ^= TOUCH_INTERRUPT_ENABLED;
  adc_start_analog_watchdog();
#ifdef __REMOTE_DESKTOP__
  touch_remote = REMOTE_NONE;
#endif
}
static void touch_stop_watchdog(void) {
  if (!(touch_status_flag & TOUCH_INTERRUPT_ENABLED)) return;
  touch_status_flag ^= TOUCH_INTERRUPT_ENABLED;
  adc_stop_analog_watchdog();
}

#if HAL_USE_GPT == TRUE
static const GPTConfig gpt3cfg = { 1000, NULL, 0x0020, 0 };
static void init_Timers(void) { gptStart(&GPTD3, &gpt3cfg); gptStartContinuous(&GPTD3, 10); }
#else
static void init_Timers(void) { initTimers(); startTimer(TIM3, 10); }
#endif

static void touch_init(void) {
  touch_prepare_sense();
  init_Timers();
  touch_start_watchdog();
}

static int touch_check(void) {
  touch_stop_watchdog();
  int stat = touch_status();
  if (stat) {
    int y = touch_measure_y();
    int x = touch_measure_x();
    touch_prepare_sense();
    if (touch_status()) { last_touch_x = x; last_touch_y = y; }
#ifdef __REMOTE_DESKTOP__
    touch_remote = REMOTE_NONE;
  } else {
    stat = touch_remote == REMOTE_PRESS;
#endif
  }
  if (stat != last_touch_status) {
    last_touch_status = stat;
    return stat ? EVT_TOUCH_PRESSED : EVT_TOUCH_RELEASED;
  }
  return stat ? EVT_TOUCH_DOWN : EVT_TOUCH_NONE;
}
static inline void touch_wait_release(void) { while (touch_check() != EVT_TOUCH_RELEASED) chThdSleepMilliseconds(5); }

static void touch_position(int *x, int *y) {
#ifdef __REMOTE_DESKTOP__
  if (touch_remote != REMOTE_NONE) { *x = last_touch_x; *y = last_touch_y; return; }
#endif
  int tx = (LCD_WIDTH  - 1 - 2*CALIBRATION_OFFSET)*(last_touch_x - config._touch_cal[0]) / (config._touch_cal[2] - config._touch_cal[0]) + CALIBRATION_OFFSET;
  int ty = (LCD_HEIGHT - 1 - 2*CALIBRATION_OFFSET)*(last_touch_y - config._touch_cal[1]) / (config._touch_cal[3] - config._touch_cal[1]) + CALIBRATION_OFFSET;
  if (tx < 0) tx = 0; else if (tx >= LCD_WIDTH)  tx = LCD_WIDTH - 1;
  if (ty < 0) ty = 0; else if (ty >= LCD_HEIGHT) ty = LCD_HEIGHT - 1;
#ifdef __FLIP_DISPLAY__
  if (VNA_MODE(VNA_MODE_FLIP_DISPLAY)) { tx = LCD_WIDTH - 1 - tx; ty = LCD_HEIGHT - 1 - ty; }
#endif
  *x = tx; *y = ty;
}

/* ===================================================================================== */
/*  Drawing                                                                              */
/* ===================================================================================== */
void jh_fill(int x, int y, int w, int h, uint16_t c) {
  if (x < 0) { w += x; x = 0; }
  if (y < 0) { h += y; y = 0; }
  if (x + w > LCD_WIDTH)  w = LCD_WIDTH - x;
  if (y + h > LCD_HEIGHT) h = LCD_HEIGHT - y;
  if (w <= 0 || h <= 0) return;
  background_color = c;
  lcd_fill(x, y, w, h);
}
int jh_textw(const char *s, int size) { int w = 0; while (*s) { uint8_t ch = (uint8_t)*s++; if (ch < FONT_START_CHAR) ch = '?'; w += FONT_GET_WIDTH(ch); } return w * size; }
void jh_text(int x, int y, const char *s, int size, uint16_t fg, uint16_t bg) {
  foreground_color = fg; background_color = bg;
  for (; *s; s++) {
    uint8_t ch = (uint8_t)*s; if (ch < FONT_START_CHAR) ch = '?';
    int w = FONT_GET_WIDTH(ch) * size;
    if (x < 0 || y < 0 || x + w > LCD_WIDTH || y + FONT_GET_HEIGHT*size > LCD_HEIGHT) { x += w; continue; }
    x += lcd_drawchar_size(ch, x, y, (uint8_t)size);
  }
}
void jh_line(int x0, int y0, int x1, int y1, uint16_t c) {
  if (x0 < 0 || x1 < 0 || y0 < 0 || y1 < 0 || x0 >= LCD_WIDTH || x1 >= LCD_WIDTH || y0 >= LCD_HEIGHT || y1 >= LCD_HEIGHT) return;
  foreground_color = c;
  lcd_line(x0, y0, x1, y1);
}
void jh_delay(int ms) { chThdSleepMilliseconds(ms); }

/* ===================================================================================== */
/*  Measurement                                                                          */
/* ===================================================================================== */
static uint8_t plot_seen, restarted;
static uint16_t base_bw; static uint32_t base_threshold;
/* 300-340 MHz sits just above the harmonic switch-over (300 MHz) where the H is weakest:
   sweep it with a 100 Hz filter. */
static void band_tuning(uint32_t f0, uint32_t f1) {
  int weak = f0 >= 290000000U && f1 <= 340000000U;
  set_bandwidth(weak && base_bw < BANDWIDTH_100 ? BANDWIDTH_100 : base_bw);
  config._harmonic_freq_threshold = base_threshold;
}
void jh_sweep(uint32_t f0, uint32_t f1) {
  if (f0 < FREQUENCY_MIN) f0 = FREQUENCY_MIN;
  band_tuning(f0, f1);
  set_sweep_points(JNPT);
  set_sweep_frequency(ST_START, f0);
  set_sweep_frequency(ST_STOP,  f1);
  set_sweep_frequency(ST_START, f0);       /* in case the old stop was below the new start */
  restarted = 1;
  sweep_mode |= SWEEP_ENABLE;
}
void jh_sweep_stop(void) { pause_sweep(); restarted = 1; }
void jh_gamma(int i, float *re, float *im) { *re = measured[0][i][0]; *im = measured[0][i][1]; }
void jh_cal_clear(void) { cal_status = 0; }
void jh_cal_measure(int std) { cal_collect(std == 0 ? CAL_OPEN : std == 1 ? CAL_SHORT : CAL_LOAD); }
void jh_cal_finish(void) { cal_done(); }
void jh_cal_term_get(int t, int i, float *re, float *im) { *re = cal_data[t][i][0]; *im = cal_data[t][i][1]; }
void jh_cal_term_set(int t, int i, float re, float im) { cal_data[t][i][0] = re; cal_data[t][i][1] = im; }
void jh_cal_apply(uint32_t f0, uint32_t f1) {
  for (int i = 0; i < JNPT; i++) {
    cal_data[ETERM_ET][i][0] = 1.0f; cal_data[ETERM_ET][i][1] = 0.0f;
    cal_data[ETERM_EX][i][0] = 0.0f; cal_data[ETERM_EX][i][1] = 0.0f;
  }
  if (f0 < FREQUENCY_MIN) f0 = FREQUENCY_MIN;
  cal_frequency0 = f0; cal_frequency1 = f1; cal_sweep_points = JNPT;
  cal_power = current_props._power;
  cal_status = CALSTAT_LOAD | CALSTAT_OPEN | CALSTAT_SHORT | CALSTAT_ES | CALSTAT_ER | CALSTAT_APPLY;
  lastsaveid = NO_SAVE_SLOT;
}

/* ===================================================================================== */
/*  Storage: the stock calibration slot area (0x08018000, 15 pages of 2 KB)              */
/* ===================================================================================== */
uint8_t *jh_scratch(void) { return (uint8_t *)spi_buffer; }
const uint8_t *jh_page(int page) { return (const uint8_t *)(SAVE_PROP_CONFIG_ADDR + (uint32_t)page * FLASH_PAGESIZE); }
int jh_pages(void) { return (SAVE_FULL_AREA_SIZE - SAVE_CONFIG_SIZE) / FLASH_PAGESIZE; }
int jh_page_write(int page, const uint8_t *buf) {
  if (page < 0 || page >= jh_pages()) return 1;
  uint16_t *dst = (uint16_t *)(SAVE_PROP_CONFIG_ADDR + (uint32_t)page * FLASH_PAGESIZE);
  flash_program_half_word_buffer(dst, (uint16_t *)buf, FLASH_PAGESIZE);   /* erases the page first */
  return memcmp(dst, buf, FLASH_PAGESIZE) != 0;
}
/* clock chip profile used by the NanoVNA-D core: 0 SI5351, 1 MS5351, 2 SWC5351 */
int jh_clock(void) { return config._band_mode < 3 ? config._band_mode : 0; }
void jh_clock_set(int m) { config._band_mode = (uint8_t)m; si5351_set_band_mode(config._band_mode); config_save(); }
int jh_setting(int i) { return config._reserved[i] == 0xFF ? 0 : config._reserved[i]; }
void jh_setting_set(int i, int v) { config._reserved[i] = (uint8_t)v; config_save(); }
unsigned jh_batt_mv(void) { int v = adc_vbat_read(); return v < 0 ? 0 : (unsigned)v; }
const char *jh_core_version(void) { return "VERSION " VERSION " (DISLORD)"; }

/* ===================================================================================== */
/*  Touch calibration, touch test, message box, DFU (from NanoVNA-D ui.c)                */
/* ===================================================================================== */
static void getTouchPoint(uint16_t x, uint16_t y, const char *name, int16_t *data) {
  lcd_set_colors(LCD_FG_COLOR, LCD_BG_COLOR);
  lcd_clear_screen();
  lcd_blitBitmap(x, y, TOUCH_MARK_W, TOUCH_MARK_H, (const uint8_t*)touch_bitmap);
  lcd_printf((LCD_WIDTH-FONT_STR_WIDTH(18))/2, (LCD_HEIGHT-FONT_GET_HEIGHT)/2, "TOUCH %s *", name);
  touch_wait_release();
  data[0] = last_touch_x;
  data[1] = last_touch_y;
}
void ui_touch_cal_exec(void) {
  const uint16_t x1 = CALIBRATION_OFFSET - TOUCH_MARK_X;
  const uint16_t y1 = CALIBRATION_OFFSET - TOUCH_MARK_Y;
  const uint16_t x2 = LCD_WIDTH  - 1 - CALIBRATION_OFFSET - TOUCH_MARK_X;
  const uint16_t y2 = LCD_HEIGHT - 1 - CALIBRATION_OFFSET - TOUCH_MARK_Y;
  uint16_t p1 = 0, p2 = 2;
#ifdef __FLIP_DISPLAY__
  if (VNA_MODE(VNA_MODE_FLIP_DISPLAY)) { p1 = 2; p2 = 0; }
#endif
  getTouchPoint(x1, y1, "UPPER LEFT", &config._touch_cal[p1]);
  getTouchPoint(x2, y2, "LOWER RIGHT", &config._touch_cal[p2]);
}
void ui_touch_draw_test(void) {
  int x0, y0, x1, y1;
  lcd_set_colors(LCD_FG_COLOR, LCD_BG_COLOR);
  lcd_clear_screen();
  lcd_drawstring(OFFSETX, LCD_HEIGHT - FONT_GET_HEIGHT, "TOUCH TEST: DRAG PANEL, PRESS BUTTON TO FINISH");
  while (1) {
    if (btn_check() & EVT_BUTTON_SINGLE_CLICK) break;
    if (touch_check() == EVT_TOUCH_PRESSED) {
      touch_position(&x0, &y0);
      do {
        lcd_printf(10, 30, "%3d %3d ", x0, y0);
        chThdSleepMilliseconds(50);
        touch_position(&x1, &y1);
        lcd_line(x0, y0, x1, y1);
        x0 = x1; y0 = y1;
      } while (touch_check() != EVT_TOUCH_RELEASED);
    }
  }
}
void ui_message_box(const char *header, const char *text, uint32_t delay) {
  jh_fill((LCD_WIDTH-MESSAGE_BOX_WIDTH)/2, LCD_HEIGHT/2-40, MESSAGE_BOX_WIDTH, 60, RGB565(30,40,52));
  if (header) jh_text((LCD_WIDTH-MESSAGE_BOX_WIDTH)/2 + 10, LCD_HEIGHT/2-35, header, 1, RGB565(0,230,120), RGB565(30,40,52));
  if (text)   jh_text((LCD_WIDTH-MESSAGE_BOX_WIDTH)/2 + 10, LCD_HEIGHT/2-15, text,   1, RGB565(235,240,245), RGB565(30,40,52));
  do {
    chThdSleepMilliseconds(delay == 0 ? 50 : delay);
  } while (delay == 0 && btn_check() != EVT_BUTTON_SINGLE_CLICK && touch_check() != EVT_TOUCH_PRESSED);
}
#ifdef __DFU_SOFTWARE_MODE__
void ui_enter_dfu(void) {
  touch_stop_watchdog();
  jh_fill(0, 0, LCD_WIDTH, LCD_HEIGHT, RGB565(14,18,24));
  jh_text(10, 20, "FIRMWARE UPDATE MODE (DFU)", 2, RGB565(0,230,120), RGB565(14,18,24));
  jh_text(10, 60, "CONNECT USB AND FLASH WITH DFU-UTIL.", 1, RGB565(235,240,245), RGB565(14,18,24));
  jh_text(10, 76, "TO LEAVE, SWITCH THE NANOVNA OFF AND ON.", 1, RGB565(235,240,245), RGB565(14,18,24));
  boardDFUEnter();
}
int jh_dfu_available(void) { return 1; }
void jh_dfu(void) { ui_enter_dfu(); }
#else
int jh_dfu_available(void) { return 0; }
void jh_dfu(void) {}
#endif
void jh_touch_cal(void) { ui_touch_cal_exec(); config_save(); }
void jh_touch_test(void) { ui_touch_draw_test(); }

/* ===================================================================================== */
/*  Entry points the rest of the firmware expects from ui.c / plot.c                     */
/* ===================================================================================== */
void handle_button_interrupt(uint16_t channel) { (void)channel; operation_requested |= OP_LEVER; }
void handle_touch_interrupt(void) { operation_requested |= OP_TOUCH; }

#if HAL_USE_EXT == TRUE
static void handle_button_ext(EXTDriver *extp, expchannel_t channel) { (void)extp; handle_button_interrupt((uint16_t)channel); }
static const EXTConfig extcfg = {{
  {EXT_CH_MODE_DISABLED, NULL},
  {EXT_CH_MODE_RISING_EDGE | EXT_CH_MODE_AUTOSTART | EXT_MODE_GPIOA, handle_button_ext},
  {EXT_CH_MODE_RISING_EDGE | EXT_CH_MODE_AUTOSTART | EXT_MODE_GPIOA, handle_button_ext},
  {EXT_CH_MODE_RISING_EDGE | EXT_CH_MODE_AUTOSTART | EXT_MODE_GPIOA, handle_button_ext},
}};
static void init_EXT(void) { extStart(&EXTD1, &extcfg); }
#else
static void init_EXT(void) {
  extStart();
  ext_channel_enable(1, EXT_CH_MODE_RISING_EDGE | EXT_MODE_GPIOA);
  ext_channel_enable(2, EXT_CH_MODE_RISING_EDGE | EXT_MODE_GPIOA);
  ext_channel_enable(3, EXT_CH_MODE_RISING_EDGE | EXT_MODE_GPIOA);
}
#endif

void load_default_properties(void);
void ui_init(void) {
  adc_init();
  init_EXT();
  touch_init();
#ifdef __LCD_BRIGHTNESS__
  lcd_setBrightness(config._brightness);
#endif
  load_default_properties();          /* start clean: no delay, offset or smoothing left over from stock settings */
  base_bw = config._bandwidth; base_threshold = config._harmonic_freq_threshold;
  if (config._reserved[2] != 0xA5) {  /* first JoAT boot: MS5351 clock profile (v3.6 / v3.7 boards); changeable in MENU */
    config._reserved[2] = 0xA5;
    config._band_mode = 1;
    si5351_set_band_mode(config._band_mode);
    config_save();
  }
  pause_sweep();
}
void plot_init(void) { ju_init(); }

static void lever(uint16_t st) {
  if (st & EVT_BUTTON_SINGLE_CLICK) { ju_event(JE_OK, 0, 0); return; }
  if (st & EVT_DOWN) ju_event(JE_LEFT, 0, 0);
  if (st & EVT_UP)   ju_event(JE_RIGHT, 0, 0);
}
void ui_process(void) {
  if (operation_requested & OP_LEVER) {
    uint16_t st = btn_check();
    if (st) {
      lever(st);
      if (st & (EVT_UP | EVT_DOWN)) {             /* hold the lever to repeat */
        while ((st = btn_wait_release()) != 0) lever(st);
      }
    }
  }
  if (operation_requested & OP_TOUCH) {
    if (touch_check() == EVT_TOUCH_PRESSED) {
      int x, y; touch_position(&x, &y);
      ju_event(JE_TOUCH, x, y);
      touch_wait_release();
    }
  }
  touch_start_watchdog();
  operation_requested = OP_NONE;
}

void request_to_redraw(uint16_t mask) { if (mask == REDRAW_PLOT) plot_seen = 1; }
void draw_all(void) {
  static systime_t last_tick;
  if (plot_seen && !restarted && ju_sweeping()) ju_sweep_done();
  plot_seen = 0; restarted = 0;
  systime_t now = chVTGetSystemTimeX();
  if (now - last_tick > S2ST(2)) { last_tick = now; ju_tick(); }
}

/* stock plot.c / ui.c functions still referenced by the measurement core and the USB console */
void update_grid(freq_t fstart, freq_t fstop) { (void)fstart; (void)fstop; }
void request_to_draw_marker(uint16_t mk_idx) { (void)mk_idx; }
void plot_set_measure_mode(uint8_t mode) { (void)mode; }
uint16_t plot_get_measure_channels(void) { return 0; }
void apply_VNA_mode(uint16_t idx, vna_mode_ops operation) {
  uint16_t m = 1 << idx;
  if (operation == VNA_MODE_CLR) config._vna_mode &= ~m;
  else if (operation == VNA_MODE_SET) config._vna_mode |= m;
  else config._vna_mode ^= m;
}

/* trace names/scales used by the USB console 'trace' command */
const trace_info_t trace_info_list[MAX_TRACE_TYPE] = {
  [TRC_LOGMAG] = {.name="LOGMAG", .refpos=NGRIDY-1, .scale_unit=10.0f},  [TRC_PHASE]  = {.name="PHASE",  .refpos=NGRIDY/2, .scale_unit=90.0f},
  [TRC_DELAY]  = {.name="DELAY",  .refpos=NGRIDY/2, .scale_unit=1e-9f},  [TRC_SMITH]  = {.name="SMITH",  .scale_unit=1.0f},
  [TRC_POLAR]  = {.name="POLAR",  .scale_unit=1.0f},                     [TRC_LINEAR] = {.name="LINEAR", .scale_unit=0.125f},
  [TRC_SWR]    = {.name="SWR",    .scale_unit=0.25f},                    [TRC_REAL]   = {.name="REAL",   .refpos=NGRIDY/2, .scale_unit=0.25f},
  [TRC_IMAG]   = {.name="IMAG",   .refpos=NGRIDY/2, .scale_unit=0.25f},  [TRC_R]      = {.name="R",      .scale_unit=100.0f},
  [TRC_X]      = {.name="X",      .refpos=NGRIDY/2, .scale_unit=100.0f}, [TRC_Z]      = {.name="|Z|",    .scale_unit=50.0f},
};
const char *get_trace_typename(int t, int marker_smith_format) {
  (void)marker_smith_format;
  return (t >= 0 && t < MAX_TRACE_TYPE && trace_info_list[t].name) ? trace_info_list[t].name : "-";
}

/* the M0 has no FPU square root: fast estimate refined by Newton steps */
float sqrtf(float x) {
  if (!(x > 0.0f)) return 0.0f;
  union { float f; uint32_t u; } v = { x };
  v.u = (v.u >> 1) + 0x1FC00000u;
  float y = v.f;
  y = 0.5f * (y + x / y); y = 0.5f * (y + x / y); y = 0.5f * (y + x / y);
  return y;
}
