/* Menus and charts, from JoAT SDR for the NanoVNA-F V3. GPL-3.0-or-later. */
#pragma once
enum { EV_NONE, EV_LEFT, EV_RIGHT, EV_OK, EV_BACK };
void ui_start(void);        /* start-up screen, then the band pads */
void ui_event(int ev);
void ui_step(void);         /* one sweep point, or a piece of the scan */
void ui_stopped(void);      /* the outputs were switched off from outside, for example by RF:OFF */
