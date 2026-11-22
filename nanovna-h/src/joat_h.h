/*
 * JoAT SDR Antenna Analyzer - user interface for the NanoVNA-H (320x240).
 * Copyright (c) 2026 JoAT. Part of the JoAT SDR NanoVNA-H firmware, based on NanoVNA-D by DiSlord.
 *
 * This is free software; you can redistribute it and/or modify it under the terms of the
 * GNU General Public License as published by the Free Software Foundation; either version 3,
 * or (at your option) any later version.
 *
 * The interface (joat_ui.c) talks to the hardware only through the jh_* functions below, so the
 * same file runs in the firmware (joat_glue.c) and in a desktop simulator.
 */
#pragma once
#include <stdint.h>

#define JW   320
#define JH   240
#define JNPT 51                      /* sweep points on a band screen */

#ifdef JOAT_FIRMWARE                 /* NanoVNA SPI byte order (same as RGB565 in nanovna.h) */
#define JRGB(r,g,b) ((uint16_t)((((g)&0x1c)<<11)|(((b)&0xf8)<<5)|((r)&0xf8)|(((g)&0xe0)>>5)))
#endif
#ifndef JRGB                         /* the platform may supply its own pixel format */
#define JRGB(r,g,b) ((uint16_t)((((r)&0xF8)<<8)|(((g)&0xFC)<<3)|((b)>>3)))
#endif

/* ---- provided by the platform ---- */
void     jh_fill(int x, int y, int w, int h, uint16_t c);
void     jh_text(int x, int y, const char *s, int size, uint16_t fg, uint16_t bg);
int      jh_textw(const char *s, int size);
void     jh_line(int x0, int y0, int x1, int y1, uint16_t c);
void     jh_delay(int ms);
void     jh_sweep(uint32_t f0_hz, uint32_t f1_hz);   /* band screen: sweep this range, JNPT points */
void     jh_sweep_stop(void);
void     jh_gamma(int i, float *re, float *im);      /* reflection at point i of the last sweep (corrected if a cal is applied) */
void     jh_cal_clear(void);                         /* no correction (raw) */
void     jh_cal_measure(int std);                    /* 0 open, 1 short, 2 load: one sweep of the fitted standard */
void     jh_cal_finish(void);                        /* work out the error terms and apply them */
void     jh_cal_term_get(int t, int i, float *re, float *im);       /* t: 0 directivity, 1 source match, 2 tracking */
void     jh_cal_term_set(int t, int i, float re, float im);
void     jh_cal_apply(uint32_t f0_hz, uint32_t f1_hz);              /* after jh_cal_term_set for all points */
uint8_t *jh_scratch(void);                           /* 2048 bytes the UI may use while saving */
const uint8_t *jh_page(int page);                    /* storage pages, 2048 bytes each */
int      jh_page_write(int page, const uint8_t *buf); /* erase + program + verify; 0 = ok */
int      jh_pages(void);                             /* number of storage pages */
int      jh_clock(void);                             /* clock chip profile: 0 SI5351, 1 MS5351, 2 SWC5351 */
void     jh_clock_set(int m);
int      jh_setting(int i);                          /* small persistent settings (0..2) */
void     jh_setting_set(int i, int v);
unsigned jh_batt_mv(void);
void     jh_touch_cal(void);
void     jh_touch_test(void);
int      jh_dfu_available(void);
void     jh_dfu(void);
const char *jh_core_version(void);

/* ---- provided by joat_ui.c ---- */
enum { JE_LEFT = 1, JE_RIGHT, JE_OK, JE_TOUCH };
void ju_init(void);                  /* splash, then the home screen */
void ju_event(int ev, int x, int y);
void ju_sweep_done(void);            /* a complete sweep is ready */
void ju_tick(void);                  /* about once a second */
int  ju_sweeping(void);
