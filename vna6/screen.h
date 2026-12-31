/* JoAT VNA6 start page and pin finder, GPL-3.0-or-later. */
#pragma once
#include <stdint.h>
void screen_poll(void);
void screen_home(void);      /* bring the panel up and show the home screen */
void screen_rotate(void);    /* next of the four landscape orientations */
void screen_touch_cal(void); /* four-point touch calibration */
void screen_clocks_off(void);
void screen_synth(void);      /* redraw the synthesizer lines */
void screen_note(const char *s);   /* big green line where the last hit is shown */
int  screen_take(void);       /* 1 = the caller now draws the page */
int  screen_is_vna(void);
int  screen_is_pins(void);
void screen_pins_page(int on);     /* pin finder, or back to the home screen */
void screen_fill(int x, int y, int w, int h, uint16_t c);
void screen_text(int x, int y, const char *t, int s, uint16_t c);
void screen_sample_init(void);
/* read one port with both weak pulls; returns the mask of valid pins */
uint16_t screen_sample(unsigned port, uint16_t *dn, uint16_t *up);
void screen_dfu(int rom);        /* outputs off, show the update notice */
void screen_clock(int on, int which);   /* run or stop the clock test, show the result */
void screen_pins(void);      /* print every watched pin over USB */
